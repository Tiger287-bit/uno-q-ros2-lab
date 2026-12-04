"""
@description : UNO Q自主导航运动执行服务
             : 分段路径跟踪、最终航向调整及安全停车
"""

import json
import math
import time
import uuid
import logging
import urllib.request

from threading import Event, Thread


logger = logging.getLogger(__name__)

OWNER = "navigation_executor"

MAX_LINEAR_MMPS = 100.0
MAX_ANGULAR_RADPS = 0.6

WAYPOINT_TOLERANCE_M = 0.03
GOAL_TOLERANCE_M = 0.06
GOAL_YAW_TOLERANCE = math.radians(5)

MAX_PATH_DEVIATION_M = 0.08

# 根据实测车体尺寸计算的外接半径，单位mm。
NAV_BODY_RADIUS_MM = 137.0

# 车体周围额外安全余量，单位mm。
NAV_MARGIN_MM = 25.0

# 雷达相对底盘中心的安装偏移，单位mm。
LASER_OFFSET_X_MM = 35.04

LASER_OFFSET_Y_MM = 0.0

# 预测停车时间，包含控制延迟、看门狗及制动余量。
# 实际制动时间仍需通过实机测试验证。
NAV_STOP_HORIZON_S = 1.0

LIDAR_MAX_SCAN_AGE_S = 0.85

BROWSER_TIMEOUT_S = 1.2

MAX_TASK_TIME_S = 90.0

CONTROL_INTERVAL_S = 0.1

# MCU实际使用的轮距，单位mm。
NAV_WHEEL_BASE_MM = 153.5

# MCU换向前允许的残余轮速。
NAV_STOP_SPEED_MMPS = 15.0

# 等待新的底盘遥测及MCU停车确认。
NAV_STOP_MIN_WAIT_S = 0.15

# 超时后终止导航，不强制换向。
NAV_STOP_TIMEOUT_S = 1.2


def normalize_angle(angle):
    """
    @description : 归一化航向角
    @param angle : 航向角，单位rad
    @return : -pi至pi范围内的角度
    """

    return math.atan2(
        math.sin(angle),
        math.cos(angle)
    )


def segment_distance(point, a, b):
    """
    @description : 计算当前位置偏离路径线段的距离
    @return : 距离，单位m
    """

    dx = b[0] - a[0]
    dy = b[1] - a[1]

    length2 = dx * dx + dy * dy

    if length2 < 1e-12:

        return math.dist(point[:2], a[:2])

    t = (
        (point[0] - a[0]) * dx
        + (point[1] - a[1]) * dy
    ) / length2

    t = max(0.0, min(1.0, t))

    return math.hypot(
        point[0] - a[0] - t * dx,
        point[1] - a[1] - t * dy
    )


def angular_command(error):
    """
    @description : 计算受限角速度
    @param error : 航向误差，单位rad
    @return : 角速度，单位rad/s
    """

    speed = min(
        MAX_ANGULAR_RADPS,
        max(0.18, abs(error) * 1.8)
    )

    return math.copysign(speed, error)


def tracking_command(points, index, pose, goal_yaw):
    """
    @description : 分段路径跟踪控制
    @param points : 地图世界坐标路径点
    @param index : 当前跟踪航点索引
    @param pose : 当前机器人位姿[x,y,yaw]
    @param goal_yaw : 最终航向角，单位rad
    @return : 控制结果及航点状态
    """

    x, y, yaw = pose

    last = len(points) - 1

    index = max(1, min(index, last))

    target = points[index]

    distance = math.hypot(
        target[0] - x,
        target[1] - y
    )

    # ---------------------------------------------
    # 到达最终目标后执行原地朝向调整
    # ---------------------------------------------

    if (
        index == last
        and distance <= GOAL_TOLERANCE_M
    ):

        error = normalize_angle(
            goal_yaw - yaw
        )

        if abs(error) <= GOAL_YAW_TOLERANCE:

            return index, 0.0, 0.0, "arrived"

        return (
            index,
            0.0,
            angular_command(error),
            "final_rotation"
        )

    # ---------------------------------------------
    # 到达中间航点，先停车再切换下一段
    # ---------------------------------------------

    if (
        index < last
        and distance <= WAYPOINT_TOLERANCE_M
    ):

        return (
            index + 1,
            0.0,
            0.0,
            "waypoint_reached"
        )

    deviation = segment_distance(
        pose,
        points[index - 1],
        target
    )

    if deviation > MAX_PATH_DEVIATION_M:

        raise RuntimeError("机器人偏离规划路径")

    # ---------------------------------------------
    # 计算当前航向误差
    # ---------------------------------------------

    heading = math.atan2(
        target[1] - y,
        target[0] - x
    )

    error = normalize_angle(
        heading - yaw
    )

    # 先原地对准路径方向。
    if abs(error) > 0.18:

        return (
            index,
            0.0,
            angular_command(error),
            "aligning"
        )

    # ---------------------------------------------
    # 沿当前路径线段缓慢前进
    # ---------------------------------------------

    linear = min(
        MAX_LINEAR_MMPS,
        max(45.0, distance * 700.0)
    )

    angular = max(
        -0.25,
        min(0.25, error * 1.5)
    )

    return index, linear, angular, "tracking"


class NavigationMotionService:

    def __init__(
        self,
        motion,
        ros2,
        lidar,
        get_driver,
        invalidate_joy
    ):
        """
        @description : 初始化导航控制执行器
        """

        self.motion = motion
        self.ros2 = ros2
        self.lidar = lidar

        self.get_driver = get_driver

        self.invalidate_joy = invalidate_joy

        self.lock = motion.lock

        self._shutdown = Event()

        self._thread = None

        self.phase = "idle"

        self.reason = "等待导航"

        self.token = None

        self.plan = None

        self.index = 1

        self.started_at = 0.0

        self.last_browser = 0.0

        self.browser_sequence = -1

        self.zero_seen = False

        self.linear_mmps = 0.0

        self.angular_radps = 0.0

        self.progress_pose = None

        self.progress_at = 0.0

        self._nav_stop_at = None

    def owns(self):
        """
        @description : 判断导航是否持有底盘控制权
        """

        return self.motion.owns(
            "ros2",
            OWNER
        )

    def read_snapshot(self):
        """
        @description : 获取轻量级地图位姿及规划快照
                     : 不传输完整地图图像
        """

        with urllib.request.urlopen(
            "http://ros2:8091/nav/state",
            timeout=0.18
        ) as response:

            snapshot = json.loads(
                response.read(512 * 1024)
            )

        if snapshot.get("success") is not True:

            raise RuntimeError("导航定位服务不可用")

        age = (
            time.time_ns()
            - snapshot["sample_ns"]
        ) / 1e9

        if not -0.05 <= age <= 0.25:

            raise RuntimeError("导航快照过期")

        pose_age = snapshot.get("pose_age_s")

        if (
            not snapshot.get("manual_ready")
            or pose_age is None
            or pose_age + max(0.0, age) > 0.5
        ):

            raise RuntimeError("地图定位已失效")

        pose = snapshot.get("pose")

        if (
            not isinstance(pose, list)
            or len(pose) != 3
            or not all(
                type(v) in (float, int)
                and math.isfinite(v)
                for v in pose
            )
        ):

            raise RuntimeError("机器人位姿无效")

        return snapshot

    def check_lidar(
        self,
        linear_mmps=0.0,
        angular_radps=0.0
    ):
        """
        @description : 检查最近完整雷达扫描
                     : 全周近距离障碍物停车
        """

        scan = self.lidar._nav_scan

        status = self.lidar.get_status()

        if status["fault"] is not None:

            raise RuntimeError("雷达存在通信故障")

        if scan is None:

            raise RuntimeError("尚未收到有效雷达数据")

        scan_at, ranges, observed = scan

        age = time.monotonic() - scan_at

        if not 0 <= age <= LIDAR_MAX_SCAN_AGE_S:

            raise RuntimeError("雷达扫描过期")

        if len(ranges) != 360 or len(observed) != 360:

            raise RuntimeError("雷达扫描格式异常")

        # 每45度检查基本扫描覆盖率。
        # 无有效回波不直接解释为自由空间。
        for start in range(0, 360, 45):

            end = start + 45

            if sum(observed[start:end]) < 20:

                raise RuntimeError("雷达扫描覆盖不足")

            if sum(
                r > 0 for r in ranges[start:end]
            ) < 4:

                raise RuntimeError("雷达有效回波不足")

        # ---------------------------------------------
        # 计算机器人可能经过的安全区域。
        # ---------------------------------------------

        previous_v = abs(self.linear_mmps)

        speed = max(
            abs(linear_mmps),
            previous_v
        )

        if linear_mmps < 0 or self.linear_mmps < 0:

            raise RuntimeError("当前导航不支持倒车")

        # 根据预计停车时间计算向前扫掠距离。
        travel = speed * NAV_STOP_HORIZON_S

        now = time.monotonic()

        recent_motion = (
            now - getattr(
                self,
                "_nav_last_motion_at",
                -math.inf
            )
            <= LIDAR_MAX_SCAN_AGE_S + 0.6
        )

        # 扫描帧并非瞬时采集。
        # 对扫描期间可能发生的位移保留保守余量。
        past_translation = (
            MAX_LINEAR_MMPS * age
            if recent_motion
            else 0.0
        )

        past_rotation = (
            MAX_ANGULAR_RADPS * age
            if recent_motion
            else 0.0
        )

        turn_rate = max(
            abs(angular_radps),
            abs(self.angular_radps)
        )

        # 将曲线运动偏离直线的空间计入膨胀范围。
        curve_margin = travel * min(
            2.0,
            past_rotation +
            turn_rate * NAV_STOP_HORIZON_S / 2.0
        )

        radius = (
            NAV_BODY_RADIUS_MM
            + NAV_MARGIN_MM
            + past_translation
            + curve_margin
        )

        nearest = math.inf

        for i, distance in enumerate(ranges):

            if distance <= 0:

                continue

            nearest = min(nearest, distance)

            # 原始雷达角度顺时针增长。
            # 转换为ROS逆时针坐标系。
            angle = math.radians(-i)

            x = (
                distance * math.cos(angle)
                + LASER_OFFSET_X_MM
            )

            y = (
                distance * math.sin(angle)
                + LASER_OFFSET_Y_MM
            )

            # 直行及曲线运动采用保守的胶囊形区域。
            # 原地旋转时travel趋于0，
            # 自动退化为底盘中心的全周保护圆。
            closest_x = max(
                0.0,
                min(travel, x)
            )

            clearance = math.hypot(
                x - closest_x,
                y
            )

            if clearance <= radius:

                raise RuntimeError(
                    f"预测碰撞停车："
                    f"X={x:.0f}mm，"
                    f"Y={y:.0f}mm，"
                    f"距离={distance}mm，"
                    f"保护半径={radius:.0f}mm"
                )

        return nearest

    def check_common_safety(self):
        """
        @description : 检查通信、遥测和手柄介入
        """

        if not self.ros2.get_status()["connected"]:

            raise RuntimeError("ROS2通信中断")

        driver = self.get_driver()

        if (
            not driver["mcu_ready"]
            or not driver["telemetry_fresh"]
            or driver["fault"] is not False
        ):

            raise RuntimeError("底盘遥测或驱动器异常")

        joy = self.ros2.get_joy_control()

        if joy and joy["state"] == "ACTIVE":

            raise RuntimeError("检测到实体手柄介入")

        return driver

    def start_task(self, snapshot, plan_id):
        """
        @description : 获取导航控制权并启动任务
        @param snapshot : 当前导航快照
        @param plan_id : 用户确认的路径ID
        """

        with self.lock:

            if self.motion.is_claimed():

                raise RuntimeError("请先撤销其他运动授权")

            if self._shutdown.is_set():

                raise RuntimeError("导航执行器正在关闭")

            if (
                self._thread is None
                or not self._thread.is_alive()
            ):

                raise RuntimeError("导航执行器未运行")

            plan = snapshot.get("plan")

            if (
                not plan
                or plan.get("id") != plan_id
                or not plan.get("valid")
                or plan.get("revision")
                    != snapshot.get("revision")
            ):

                raise RuntimeError("当前路径无效，请重新规划")

            points = plan.get("points")

            if (
                not isinstance(points, list)
                or not 2 <= len(points) <= 4096
                or not all(
                    isinstance(p, list)
                    and len(p) == 2
                    and all(
                        type(v) in (float, int)
                        and math.isfinite(v)
                        for v in p
                    )
                    for p in points
                )
            ):

                raise RuntimeError("规划路径格式异常")

            yaw = plan.get("goal_yaw")

            if (
                type(yaw) not in (float, int)
                or not math.isfinite(yaw)
            ):

                raise RuntimeError("请重新设置目标朝向")

            # 避免从已经偏移的位置启动旧路径。
            if math.dist(
                snapshot["pose"][:2],
                points[0]
            ) > 0.05:

                raise RuntimeError("起点已变化，请重新规划")

            driver = self.check_common_safety()

            if not driver["ready_for_arm"]:

                raise RuntimeError("底盘尚未停车")

            self.check_lidar()

            self.motion.acquire("ros2", OWNER)

            try:

                self.plan = plan

                self.index = 1

                self.token = uuid.uuid4().hex

                self.started_at = time.monotonic()

                self.last_browser = self.started_at

                self.browser_sequence = -1

                self.progress_pose = snapshot["pose"]

                self.progress_at = self.started_at

                self.phase = "waiting_heartbeat"

                self.reason = "等待网页确认及底盘就绪"

                self.zero_seen = False

                # 先下发零速度，不立即移动。
                self.apply_command(0.0, 0.0)

                self._nav_stop_at = time.monotonic()

                self.zero_seen = True

                return self.token

            except Exception:

                self.stop_task("启动导航失败", "fault")

                raise

    def heartbeat(self, token, sequence):
        """
        @description : 接收当前导航页面的独立心跳
        """

        with self.lock:

            if (
                not self.owns()
                or token != self.token
                or type(sequence) is not int
                or sequence <= self.browser_sequence
                or time.monotonic() - self.last_browser
                    >= BROWSER_TIMEOUT_S
            ):

                return False

            self.browser_sequence = sequence

            self.last_browser = time.monotonic()

            return True

    @staticmethod
    def wheel_targets(linear, angular):
        """
        @description : 计算双轮目标速度
        @param linear : 车体线速度，单位mm/s
        @param angular : 车体角速度，单位rad/s
        @return : M1右轮及M2左轮目标速度
        """

        rotation = (
            angular * NAV_WHEEL_BASE_MM / 2.0
        )

        return (
            linear + rotation,
            linear - rotation
        )

    def apply_guarded_command(
        self,
        linear,
        angular,
        driver
    ):
        """
        @description : 执行带停车等待的导航速度控制
                     : 禁止直接切换车轮运动方向
        @param linear : 目标线速度，单位mm/s
        @param angular : 目标角速度，单位rad/s
        @param driver : 最新底盘遥测状态
        """

        now = time.monotonic()

        previous_v = self.linear_mmps
        previous_w = self.angular_radps

        previous_moving = (
            abs(previous_v) > 0.001
            or abs(previous_w) > 0.00001
        )

        requested_moving = (
            abs(linear) > 0.001
            or abs(angular) > 0.00001
        )

        # -----------------------------------------
        # 零速度指令始终允许停车
        # -----------------------------------------

        if not requested_moving:

            self.apply_command(0.0, 0.0)

            if (
                previous_moving
                or self._nav_stop_at is None
            ):

                self._nav_stop_at = time.monotonic()

            return

        # -----------------------------------------
        # 确认底盘遥测及双轮实际速度
        # -----------------------------------------

        actual = (
            driver.get("right_mmps"),
            driver.get("left_mmps")
        )

        if not all(
            type(v) in (int, float)
            and math.isfinite(v)
            for v in actual
        ):

            raise RuntimeError("双轮速度遥测无效")

        if driver.get("waiting_for_stop") not in (
            True, False
        ):

            raise RuntimeError("MCU停车状态无效")

        # -----------------------------------------
        # 等待上一次停车操作完成
        # -----------------------------------------

        if self._nav_stop_at is not None:

            elapsed = now - self._nav_stop_at

            telemetry_at = driver.get("telemetry_at")

            stopped = (
                driver.get("waiting_for_stop") is False
                and driver.get("control_mode") == "none"
                and type(telemetry_at) in (int, float)
                and telemetry_at > self._nav_stop_at
                and all(
                    abs(v) <= NAV_STOP_SPEED_MMPS
                    for v in actual
                )
            )

            if (
                elapsed < NAV_STOP_MIN_WAIT_S
                or not stopped
            ):

                if elapsed >= NAV_STOP_TIMEOUT_S:

                    raise RuntimeError(
                        "MCU停车等待超时"
                    )

                self.phase = "waiting_stop"

                self.reason = "等待MCU确认双轮停止"

                self.apply_command(0.0, 0.0)

                self.progress_at = time.monotonic()

                return

            self._nav_stop_at = None

        # -----------------------------------------
        # 判断车轮是否即将反向
        # -----------------------------------------

        old_targets = self.wheel_targets(
            previous_v,
            previous_w
        )

        new_targets = self.wheel_targets(
            linear,
            angular
        )

        reversing = any(
            abs(old) >= 0.001
            and abs(new) >= 0.001
            and old * new < 0
            for old, new in zip(
                old_targets,
                new_targets
            )
        )

        actual_reversing = any(
            abs(old) > NAV_STOP_SPEED_MMPS
            and abs(new) >= 0.001
            and old * new < 0
            for old, new in zip(
                actual,
                new_targets
            )
        )

        # 原地旋转与直行切换时先停车。
        old_rotation = (
            abs(previous_v) <= 0.001
            and abs(previous_w) > 0.00001
        )

        new_rotation = (
            abs(linear) <= 0.001
            and abs(angular) > 0.00001
        )

        switching = (
            previous_moving
            and old_rotation != new_rotation
        )

        # -----------------------------------------
        # 停车保护，不直接强制反向
        # -----------------------------------------

        if (
            reversing
            or actual_reversing
            or switching
            or driver.get("waiting_for_stop") is True
        ):

            self.phase = "waiting_stop"

            self.reason = "运动方向切换，等待双轮停止"

            self.apply_command(0.0, 0.0)

            self._nav_stop_at = time.monotonic()

            self.progress_at = self._nav_stop_at

            return

        # -----------------------------------------
        # 所有保护条件通过后才下发速度
        # -----------------------------------------

        self.apply_command(
            linear,
            angular
        )

    def apply_command(self, linear, angular):
        """
        @description : 通过现有ROS2控制权下发速度
        @param linear : 线速度，单位mm/s
        @param angular : 角速度，单位rad/s
        """

        # 根据即将执行的速度检查碰撞区域。
        self.check_lidar(
            linear,
            angular
        )

        if linear != 0.0 or angular != 0.0:

            self._nav_last_motion_at = time.monotonic()

        command = {
            "linear_mmps": linear,
            "angular_radps": angular,
            "received_at": time.monotonic()
        }

        try:

            self.motion.apply_ros2(
                OWNER,
                lambda: command
            )

        except Exception as error:

            driver = self.get_driver()

            details = (
                f"V={linear:.1f}mm/s, "
                f"W={angular:.3f}rad/s, "
                f"enabled={driver.get('enabled')}, "
                f"fault={driver.get('fault')}, "
                f"mode={driver.get('control_mode')}, "
                f"waiting_stop={driver.get('waiting_for_stop')}, "
                f"M1={driver.get('right_mmps')}, "
                f"M2={driver.get('left_mmps')}"
            )

            logger.error(
                "Navigation dispatch rejected: %s | %s",
                error,
                details
            )

            raise RuntimeError(
                f"{error} | {details}"
            ) from error

        self.linear_mmps = linear

        self.angular_radps = angular

    def stop_task(self, reason, phase="stopped"):
        """
        @description : 停止导航并释放运动控制权
                     : 不允许自动恢复旧导航任务
        """

        with self.lock:

            self.token = None

            self.zero_seen = False

            self.phase = phase

            self.reason = reason

            self.linear_mmps = 0.0

            self.angular_radps = 0.0

            self.invalidate_joy()

            if self.owns():

                try:

                    self.motion.disable_and_release(
                        "navigation_stop"
                    )

                except Exception as error:

                    self.phase = "fault"

                    self.reason = (
                        f"驱动器关闭失败：{error}"
                    )

                    raise

    def status(self):
        """
        @description : 获取自主导航执行状态
        """

        with self.lock:

            active = self.owns()

            if self.token and not active:

                self.stop_task("运动控制权已撤销")

            return {
                "active": active,
                "phase": self.phase,
                "reason": self.reason,
                "plan_id": (
                    self.plan["id"]
                    if self.plan else None
                ),
                "waypoint_index": self.index,
                "waypoint_count": (
                    len(self.plan["points"])
                    if self.plan else 0
                ),
                "linear_mmps": self.linear_mmps,
                "angular_radps": self.angular_radps
            }

    def tick(self):
        """
        @description : 执行一次导航安全与运动控制周期
        """

        with self.lock:

            if not self.owns():

                if self.token is not None:

                    self.stop_task("导航控制权已释放")

                return

            token = self.token

        # HTTP读取不占用底盘运动锁。
        try:

            snapshot = self.read_snapshot()

        except Exception as error:

            with self.lock:

                if self.owns() and self.token == token:

                    self.stop_task(
                        f"定位通信异常：{error}",
                        "fault"
                    )

            return

        with self.lock:

            if (
                not self.owns()
                or self.token != token
            ):

                return

            try:

                now = time.monotonic()

                if (
                    now - self.last_browser
                    >= BROWSER_TIMEOUT_S
                ):

                    raise RuntimeError("导航网页心跳超时")

                if (
                    now - self.started_at
                    >= MAX_TASK_TIME_S
                ):

                    raise RuntimeError("导航任务超时")

                driver = self.check_common_safety()

                self.check_lidar()

                plan = snapshot.get("plan")

                if (
                    not plan
                    or plan.get("id") != self.plan["id"]
                    or snapshot.get("revision")
                        != self.plan["revision"]
                ):

                    raise RuntimeError("地图或规划路径已变化")

                # 启动后等待新的网页心跳和驱动确认。
                if (
                    self.browser_sequence < 0
                    or driver["enabled"] is not True
                ):

                    if (
                        driver["enabled"] is not True
                        and now - self.started_at > 0.5
                    ):

                        raise RuntimeError("驱动器未正常使能")

                    self.apply_command(0.0, 0.0)

                    return

                if driver["control_mode"] not in (
                    "none", "chassis"
                ):

                    raise RuntimeError("底盘控制模式异常")

                pose = snapshot["pose"]

                index, linear, angular, phase = (
                    tracking_command(
                        self.plan["points"],
                        self.index,
                        pose,
                        self.plan["goal_yaw"]
                    )
                )

                if phase == "arrived":

                    self.stop_task(
                        "已到达目标位置及朝向",
                        "arrived"
                    )

                    return

                # 检测运动指令发出后长期无位姿变化。
                moved = math.dist(
                    pose[:2],
                    self.progress_pose[:2]
                )

                rotated = abs(
                    normalize_angle(
                        pose[2] - self.progress_pose[2]
                    )
                )

                if moved >= 0.015 or rotated >= 0.05:

                    self.progress_pose = pose

                    self.progress_at = now

                elif (
                    now - self.progress_at > 4.0
                    and (linear or angular)
                ):

                    raise RuntimeError("机器人长时间无运动反馈")

                self.index = index

                self.phase = phase

                self.reason = {
                    "aligning": "正在对准路径方向",
                    "tracking": "正在跟踪路径",
                    "waypoint_reached": "切换下一路径点",
                    "final_rotation": "调整最终车头朝向"
                }.get(phase, phase)

                self.apply_guarded_command(
                    linear,
                    angular,
                    driver
                )

            except Exception as error:

                logger.warning(
                    "Navigation stopped: %s",
                    error
                )

                self.stop_task(
                    str(error),
                    "fault"
                )

    def _run(self):
        """
        @description : 独立导航控制线程
        """

        while not self._shutdown.is_set():

            started = time.monotonic()

            try:

                self.tick()

            except Exception:

                logger.exception(
                    "Navigation safety stop failed"
                )

                # 不继续发送运动指令。
                # 保留已有MCU看门狗作为最后保护。

            elapsed = time.monotonic() - started

            self._shutdown.wait(
                max(
                    0.0,
                    CONTROL_INTERVAL_S - elapsed
                )
            )

    def start(self):
        """
        @description : 启动导航控制线程
        """

        self._thread = Thread(
            target=self._run,
            name="navigation-motion",
            daemon=True
        )

        self._thread.start()

    def shutdown(self):
        """
        @description : 关闭导航执行器
        """

        self._shutdown.set()

        try:

            if self.owns():

                self.stop_task("App正在关闭")

        finally:

            if self._thread is not None:

                self._thread.join(timeout=4.0)

"""
@description : Motor PID Lab 应用入口
             : WebUI、轮速控制、差速底盘及实时遥测
"""

import logging
from services.system_log_service import SystemLogService
import time


from arduino.app_utils import App
from arduino.app_bricks.web_ui import WebUI

from services.vision_service import VisionService

from core.protocol import (
    PROTOCOL_VERSION,
    COMMAND_EVENT,
    MESSAGE_EVENT,
    get_timestamp,
    create_message,
    dispatch_message
)

from services.mcu_service import (
    MCUService,
    MCU_RPC_VERSION,
    WHEEL_DIAMETER_MM,
    WHEEL_BASE_MM,
    MAX_TARGET_MMPS,
    MAX_CHASSIS_LINEAR_MMPS,
    MAX_CHASSIS_ANGULAR_RADPS,
    CHASSIS_COMMAND_TIMEOUT_MS
)

from services.wheel_imu_ekf import WheelImuEKF, finite

from services.odom_origin import OdomOrigin
from services.joystick_ros2_service import JoystickROS2Service
from services.slam_web_service import SlamWebService
from services.lidar_service import (
    LidarService,
    LIDAR_DYNAMIC_TEST
)
from services.motion_control_service import MotionControlService
from services.ros2_motion_service import ROS2MotionService

from services.navigation_motion_service import (
    NavigationMotionService
)

from services.encoder_telemetry_service import (
    EncoderTelemetryService,
    ENCODER_CPR
)


# =====================================================
# 1. 应用配置
# =====================================================

APP_NAME = "Motor PID Lab"

APP_VERSION = "0.7.0"

WEBUI_PORT = 7000

MCU_PROBE_INTERVAL = 2.0

TELEMETRY_INTERVAL = 0.1

CONTROLLER_TIMEOUT = 1.5

logger = logging.getLogger("motor_pid_lab")

system_logs = SystemLogService()


# =====================================================
# 2. 服务实例
# =====================================================

ui = WebUI(port=WEBUI_PORT)

vision_service = VisionService(
    camera_device="/dev/v4l/by-id/usb-openaicam_openaicam_2505121128-video-index0"
)

mcu_service = MCUService()

encoder_telemetry_service = EncoderTelemetryService()

wheel_imu_ekf = WheelImuEKF()

odom_origin = OdomOrigin()

ros2_service = JoystickROS2Service()

slam_web = SlamWebService()

_slam_busy = False
_slam_revision = 0
_slam_may_be_active = False

lidar_service = LidarService(
    mcu_service,
    ros2_service
)


# =====================================================
# 3. 应用运行状态
# =====================================================

_next_mcu_probe_at = 0.0

_last_status_log_key = None

_last_telemetry_error_key = None

_latest_telemetry = None
_latest_telemetry_at = 0.0

motion_control = MotionControlService(
    mcu_service,
    webui_timeout_s=CONTROLLER_TIMEOUT,
    ros2_timeout_s=0.3
)

_control_lock = motion_control.lock
ros2_motion = ROS2MotionService(ros2_service, motion_control)

navigation_motion = NavigationMotionService(
    motion_control,
    ros2_service,
    lidar_service,
    lambda: get_ros2_driver_state(),
    lambda: invalidate_joy_press()
)
_ros2_arm_epoch = 0

# 手柄实体授权状态。
_joy_arm_after_ns = time.time_ns()
_joy_press_seen = None
_joy_feedback = "等待手柄回中并长按使能键"

_odom_reset_sequence = 0

_odom_reset_deadline = 0.0

_odom_reset_status = {
    "request_id": 0,
    "state": "idle",
    "message": "",
    "origin_id": 0
}


# =====================================================
# 4. 标准响应消息
# =====================================================

def create_device_status(status=None):
    """
    @description : 创建设备状态消息
    @param status : 可选 MCU 状态
    @return : 标准状态消息
    """

    current_status = (
        mcu_service.get_status()
        if status is None
        else dict(status)
    )

    current_status.update({
        "server": APP_NAME,
        "server_version": APP_VERSION,
        "speed_unit": "mm/s",
        "angular_speed_unit": "rad/s"
    })

    return create_message(
        "device.status",
        current_status
    )


def create_command_ack(
    command,
    success,
    result=None,
    message=None
):
    """
    @description : 创建控制指令确认消息
    @return : 标准 ACK 消息
    """

    payload = {
        "command": command,
        "success": success
    }

    if result is not None:
        payload["result"] = result

    if message is not None:
        payload["message"] = message

    return create_message(
        "ack",
        payload
    )


# =====================================================
# 5. 客户端运动控制权管理
# =====================================================

def require_controller(sid):

    return motion_control.require(
        "webui",
        sid
    )


def disable_and_release():

    return motion_control.disable_and_release()


def enable_controller(sid):

    if _slam_busy:
        raise RuntimeError("SLAM操作正在执行")

    if ros2_service.control_source != "keyboard":

        raise RuntimeError(
            "请先切换到键盘控制模式"
        )


    return motion_control.acquire(
        "webui",
        sid
    )


def check_controller_timeout():

    motion_control.check_timeout()


# =====================================================
# 6. 客户端连接及断开
# =====================================================

def handle_connect(sid):
    """
    @description : 处理客户端连接
    @param sid : Socket.IO 客户端 ID
    """

    logger.info(
        "Client connected: %s",
        sid
    )

    try:

        ui.send_message(
            MESSAGE_EVENT,
            create_device_status(),
            room=sid
        )

    except Exception:

        logger.exception(
            "Failed to send initial device status."
        )


def handle_disconnect(sid):
    """
    @description : 客户端断开时释放运动控制权
    @param sid : Socket.IO 客户端 ID
    """

    logger.info(
        "Client disconnected: %s",
        sid
    )

    with _control_lock:

        if not motion_control.owns("webui", sid):
            return

        try:

            disable_and_release()

        except Exception:

            logger.warning(
                "Disconnect stop failed; "
                "MCU timeout protection remains active."
            )


# =====================================================
# 7. 基础通信指令
# =====================================================

def handle_hello(message):
    """
    @description : 处理应用协议握手
    @return : 当前设备状态
    """

    return create_device_status()


def handle_test(message):
    """
    @description : 处理通信回环测试
    @return : 测试响应
    """

    return create_message(
        "test.response",
        {
            "success": True,
            "message": "Socket.IO communication successful.",
            "echo": message["payload"]
        }
    )


def handle_ping(message):
    """
    @description : 处理通信延迟检测
    @return : Pong 响应
    """

    return create_message(
        "pong",
        {
            "client_timestamp": message.get("timestamp"),
            "server_timestamp": get_timestamp()
        }
    )


def handle_device_status(message):
    """
    @description : 获取 MCU 当前连接状态
    @return : 设备状态消息
    """

    return create_device_status()


# =====================================================
# 8. 运动控制心跳
# =====================================================

def handle_motion_heartbeat(sid, message):
    """
    @description : 刷新当前客户端运动控制心跳
    @param sid : Socket.IO 客户端 ID
    @return : 心跳确认消息
    """

    with _control_lock:

        if not motion_control.owns(
            "webui", sid
        ):
            return create_message(
                "motion.heartbeat.ack",
                {"success": False}
            )

        try:

            motion_control.heartbeat_webui(sid)

            success = True

        except Exception:

            try:

                disable_and_release()

            except Exception:

                logger.warning(
                    "Heartbeat safety stop failed."
                )

            success = False

        return create_message(
            "motion.heartbeat.ack",
            {"success": success}
        )


def handle_motion_release(sid, message):
    """
    @description : 主动释放运动控制权
    @param sid : Socket.IO 客户端 ID
    @return : 控制权释放结果
    """

    with _control_lock:

        if not motion_control.owns(
            "webui", sid
        ):
            return create_message(
                "motion.release.ack",
                {"success": False}
            )

        try:

            disable_and_release()

            success = True

        except Exception:

            success = False

        return create_message(
            "motion.release.ack",
            {"success": success}
        )


# =====================================================
# 9. 构建电机及底盘状态
# =====================================================

def build_motor_snapshot(
    counts,
    speed=None,
    chassis=None
):
    """
    @description : 构建双轮电机及底盘完整状态
    @param counts : 编码器及驱动器状态
    @param speed : 双轮速度 PID 状态
    @param chassis : 底盘状态
    @return : 完整状态字典
    """

    motors = {}

    for motor_id, side, prefix in (
        ("M1", "right", "m1"),
        ("M2", "left", "m2")
    ):

        pid = (
            speed["motors"][motor_id]
            if speed is not None
            else None
        )

        pwm = (
            pid["pwm"]
            if pid is not None
            else counts[f"{prefix}_pwm"]
        )

        direction = (
            "forward"
            if pwm > 0
            else "reverse"
            if pwm < 0
            else "stopped"
        )

        motor = {
            "side": side,
            "count": counts[f"{prefix}_count"],
            "encoder_count": counts[f"{prefix}_count"],
            "pwm": pwm,
            "enabled": counts["driver_enabled"],
            "direction": direction
        }

        if pid is not None:

            motor.update(pid)

            motor["rpm"] = pid["actual_rpm"]

            motor["linear_speed_mmps"] = (
                pid["actual_mmps"]
            )

            motor["linear_speed_mps"] = round(
                pid["actual_mmps"] / 1000.0,
                6
            )

        motors[motor_id] = motor

    snapshot = {
        "driver_enabled": counts["driver_enabled"],
        "driver_fault": counts["driver_fault"],
        "encoder_cpr": ENCODER_CPR,
        "wheel_diameter_mm": WHEEL_DIAMETER_MM,
        "wheel_base_mm": WHEEL_BASE_MM,
        "speed_unit": "mm/s",
        "angular_speed_unit": "rad/s",
        "motors": motors
    }

    if chassis is not None:

        snapshot["chassis"] = dict(chassis)

        snapshot["control_mode"] = (
            chassis["control_mode"]
        )

    return snapshot


# =====================================================
# 10. 构建实时遥测
# =====================================================


def update_fused_odom(chassis, timestamp_s):
    """
    @description : 根据底盘遥测更新融合里程计
    @param chassis : MCU 底盘状态快照
    @param timestamp_s : 底盘快照接收时间
    @return : EKF 融合里程计状态
    """

    try:

        odom = chassis.get("odom")

        imu = chassis.get("imu")

        current = wheel_imu_ekf.snapshot()

        # 初始化阶段等待有效轮式里程计，
        # 避免 MCU 尚未就绪时直接锁定 EKF。

        if (
            current["mode"] == "waiting"
            and (
                not isinstance(odom, dict)
                or odom.get("valid") is not True
            )
        ):

            return current

        return wheel_imu_ekf.update(
            odom,
            imu,
            timestamp_s
        )

    except Exception:

        logger.exception(
            "Wheel IMU EKF update failed."
        )

        # 融合模块异常不影响原有底盘控制

        return wheel_imu_ekf.invalidate(
            "ekf_internal_error"
        )


def invalidate_fused_odom(reason):
    """
    @description : 标记已经建立基准的融合里程计失效
    @param reason : 失效原因
    """

    if wheel_imu_ekf.snapshot()["valid"]:

        wheel_imu_ekf.invalidate(reason)

        logger.warning(
            "Fused odometry invalidated: %s",
            reason
        )



def can_reset_odom(telemetry, raw_odom):
    """
    @description : 检查是否允许重置里程计
    @return : 不允许时返回原因，允许时返回 None
    """

    if not mcu_service.is_ready():

        return "MCU is not ready."

    if not odom_origin.valid_pose(raw_odom):

        return "Raw odometry is invalid."

    if motion_control.is_claimed():

        return "Release motion control first."

    if telemetry.get("driver_enabled") is not False:

        return "Disable motor driver first."

    if telemetry.get("control_mode") != "none":

        return "Chassis control is active."

    if raw_odom.get("velocity_valid") is not True:

        return "Odometry velocity is unavailable."

    linear = raw_odom.get("linear_mps")

    angular = raw_odom.get("angular_radps")

    if (
        not finite(linear)
        or not finite(angular)
        or abs(linear) > 0.005
        or abs(angular) > 0.015
    ):

        return "Robot is moving."

    for motor_id in ("M1", "M2"):

        motor = telemetry.get(
            "motors", {}
        ).get(motor_id, {})

        speed = motor.get("actual_mmps")

        if (
            motor.get("mode") != "stop"
            or motor.get("pwm") != 0
            or not finite(speed)
            or abs(speed) > 5.0
        ):

            return "Both wheels must be stopped."

    imu = telemetry.get(
        "chassis", {}
    ).get("imu", {})

    if imu.get("valid") is True:

        gyro = imu.get("yaw_rate_radps")

        if not finite(gyro) or abs(gyro) > 0.015:

            return "Robot is rotating."

    return None


def request_odom_reset(payload: dict):
    """
    @description : 提交里程计重置请求
    @param payload : 用户确认信息
    @return : 重置请求受理状态
    """

    global _odom_reset_sequence
    global _odom_reset_deadline
    global _odom_reset_status

    if payload.get("confirm") is not True:

        return {
            "success": False,
            "message": "Reset confirmation required."
        }

    revision = _slam_revision

    slam_state = slam_web.status()

    with _control_lock:

        if (
            _slam_busy
            or _slam_may_be_active
            or revision != _slam_revision
            or not slam_state.get("success")
            or slam_state.get("running")
            or slam_state.get("manual_active")
        ):

            return {
                "success": False,
                "message": "请先停止SLAM建图再重置里程计"
            }

        telemetry = _latest_telemetry

        now = time.monotonic()

        if (
            telemetry is None
            or now - _latest_telemetry_at > 0.5
        ):

            return {
                "success": False,
                "message": "Telemetry unavailable or stale."
            }

        raw = telemetry.get(
            "chassis", {}
        ).get("raw_odom")

        reason = can_reset_odom(
            telemetry,
            raw
        )

        if reason:

            return {
                "success": False,
                "message": reason
            }

        if (
            _odom_reset_status["state"] == "pending"
            and now < _odom_reset_deadline
        ):

            return {
                "success": False,
                "message": "Reset request already pending."
            }

        _odom_reset_sequence += 1

        _odom_reset_deadline = now + 2.0

        _odom_reset_status = {
            "request_id": _odom_reset_sequence,
            "state": "pending",
            "message": "Waiting for next telemetry sample.",
            "origin_id": odom_origin.origin_id
        }

        return {
            "success": True,
            **_odom_reset_status
        }


def expire_odom_reset():
    """
    @description : 清除超时的原点重置请求
    """

    global _odom_reset_status

    with _control_lock:

        if (
            _odom_reset_status["state"] == "pending"
            and time.monotonic() >= _odom_reset_deadline
        ):

            _odom_reset_status = {
                **_odom_reset_status,
                "state": "failed",
                "message": "Odometry reset request expired."
            }


def update_odom_origin(
    telemetry,
    chassis,
    timestamp_s
):
    """
    @description : 在遥测循环中统一处理原点及 EKF
    """

    global _odom_reset_status

    raw = chassis.get("odom")

    raw_snapshot = (
        dict(raw)
        if isinstance(raw, dict)
        else {"valid": False}
    )

    # 保留 MCU 原始位姿，用于诊断

    raw_snapshot["frame_id"] = "mcu_odom"

    telemetry["chassis"]["raw_odom"] = raw_snapshot

    with _control_lock:

        expire_odom_reset()

        if _odom_reset_status["state"] == "pending":

            reason = can_reset_odom(
                telemetry,
                raw
            )

            if reason is None:

                # 统一重置原点及 EKF 内部状态

                origin_id = odom_origin.reset(raw)

                wheel_imu_ekf.reset()

                _odom_reset_status = {
                    **_odom_reset_status,
                    "state": "completed",
                    "message": "Odometry origin reset.",
                    "origin_id": origin_id
                }

                logger.info(
                    "Odometry origin reset: %s",
                    origin_id
                )

            else:

                _odom_reset_status = {
                    **_odom_reset_status,
                    "state": "failed",
                    "message": reason
                }

        # 原始轮式位姿转换至统一原点

        projected = odom_origin.transform(raw)

        telemetry["chassis"]["odom"] = projected

        # EKF 接收转换后的轮式位姿
        # 编码器累计距离仍保持连续

        fusion_input = dict(chassis)

        fusion_input["odom"] = projected

        fused = update_fused_odom(
            fusion_input,
            timestamp_s
        )

        fused["origin_id"] = odom_origin.origin_id

        telemetry["chassis"]["fused_odom"] = fused

        telemetry["chassis"]["odom_reset"] = dict(
            _odom_reset_status
        )


def build_telemetry(counts, speed, chassis):
    """
    @description : 合并编码器、PID 与底盘遥测
    @param counts : 编码器快照
    @param speed : PID 快照
    @param chassis : 底盘状态快照
    @return : 完整遥测消息
    """

    telemetry = encoder_telemetry_service.update(
        counts
    )

    snapshot = build_motor_snapshot(
        counts,
        speed,
        chassis
    )

    telemetry.update({
        "driver_enabled": snapshot["driver_enabled"],
        "driver_fault": snapshot["driver_fault"],

        "encoder_cpr": ENCODER_CPR,

        "wheel_diameter_mm": WHEEL_DIAMETER_MM,
        "wheel_base_mm": WHEEL_BASE_MM,

        "speed_unit": "mm/s",
        "angular_speed_unit": "rad/s",

        "control_mode": chassis["control_mode"],

        "pid_sample_interval_ms": speed["sample_interval_ms"],
        "pid_rpc_latency_ms": speed["latency_ms"],

        "chassis_rpc_latency_ms": chassis["latency_ms"],

        "chassis": dict(chassis)
    })

    for motor_id in ("M1", "M2"):

        telemetry["motors"][motor_id].update(
            snapshot["motors"][motor_id]
        )

    return telemetry


# =====================================================
# 11. 运动控制指令
# =====================================================

def handle_motor_command(sid, message):
    """
    @description : 处理单轮及底盘运动控制指令
    @param sid : Socket.IO 客户端 ID
    @param message : 控制消息
    @return : 控制指令 ACK
    """

    global _ros2_arm_epoch

    command = message.get("command")

    payload = message.get("payload", {})

    try:

        with _control_lock:

            if command in (
                "motor.disable",
                "motor.stop_all",
                "motor.stop",
                "chassis.stop"
            ):

                _ros2_arm_epoch += 1
                invalidate_joy_press()

            # -----------------------------------------
            # 11.1 安全停止
            # -----------------------------------------

            if (
                command in (
                    "motor.disable",
                    "motor.stop_all",
                    "motor.stop",
                    "chassis.stop"
                )
                and motion_control.get_status()["source"] == "ros2"
            ):

                result = motion_control.disable_and_release(
                    "webui_stop"
                )

                return create_command_ack(
                    command,
                    True,
                    {
                        **result,
                        "enabled": False,
                        "motor_id": payload.get("motor_id"),
                        "pwm": 0,
                        "motors": {
                            "M1": {"pwm": 0},
                            "M2": {"pwm": 0}
                        }
                    }
                )

            if command == "motor.disable":

                result = disable_and_release()

                return create_command_ack(
                    command,
                    True,
                    {
                        **result,
                        "enabled": False
                    }
                )

            if command == "motor.stop_all":

                result = mcu_service.stop_all_motors()

                return create_command_ack(
                    command,
                    True,
                    {
                        **result,
                        "motors": {
                            "M1": {"pwm": 0},
                            "M2": {"pwm": 0}
                        }
                    }
                )

            if command == "motor.stop":

                motor_id = payload.get("motor_id")

                result = mcu_service.stop_motor(
                    motor_id
                )

                return create_command_ack(
                    command,
                    True,
                    {
                        **result,
                        "motor_id": motor_id,
                        "pwm": 0
                    }
                )

            if command == "chassis.stop":

                result = mcu_service.stop_chassis()

                return create_command_ack(
                    command,
                    True,
                    result
                )

            # -----------------------------------------
            # 11.2 普通控制就绪检查
            # -----------------------------------------

            if not mcu_service.is_ready():

                raise RuntimeError("MCU is not ready.")

            # -----------------------------------------
            # 11.3 驱动器使能
            # -----------------------------------------

            if command == "motor.enable":

                result = enable_controller(sid)

                return create_command_ack(
                    command,
                    True,
                    {
                        **result,
                        "enabled": True
                    }
                )

            # -----------------------------------------
            # 11.4 开环 PWM 控制
            # -----------------------------------------

            # 双轮开环PWM联合输出。
            # 复用已有控制权仲裁及单轮RPC接口。

            if command == "motor.set_pwms":

                require_controller(sid)

                m1_pwm = payload.get("m1_pwm")
                m2_pwm = payload.get("m2_pwm")

                # 两轮参数必须在实际下发之前全部验证。
                for value in (m1_pwm, m2_pwm):

                    if (
                        type(value) is not int
                        or not -255 <= value <= 255
                    ):

                        raise ValueError(
                            "Dual motor PWM out of range."
                        )

                try:

                    # 先下发M1右轮PWM。
                    m1_result = mcu_service.set_motor_pwm(
                        "M1",
                        m1_pwm
                    )

                    # 再次确认当前控制权仍然有效。
                    require_controller(sid)

                    # 再下发M2左轮PWM。
                    m2_result = mcu_service.set_motor_pwm(
                        "M2",
                        m2_pwm
                    )

                except Exception:

                    # 任意一轮失败，尝试关闭双轮驱动器，
                    # 同时撤销当前WebUI运动控制权。
                    try:

                        disable_and_release()

                    except Exception:

                        logger.exception(
                            "Dual PWM safety stop failed."
                        )

                    raise

                logger.info(
                    "Dual PWM applied: M1=%s, M2=%s",
                    m1_pwm,
                    m2_pwm
                )

                return create_command_ack(
                    command,
                    True,
                    {
                        "motors": {
                            "M1": {
                                "pwm": m1_pwm,
                                "result": m1_result
                            },
                            "M2": {
                                "pwm": m2_pwm,
                                "result": m2_result
                            }
                        }
                    }
                )

            if command == "motor.set_pwm":

                require_controller(sid)

                motor_id = payload.get("motor_id")

                pwm = payload.get("pwm")

                direction = payload.get("direction")

                if (
                    type(pwm) is not int
                    or not 0 <= pwm <= 255
                ):
                    raise ValueError("PWM out of range.")

                if direction not in (
                    "forward",
                    "reverse"
                ):
                    raise ValueError(
                        "Invalid motor direction."
                    )

                signed_pwm = (
                    pwm
                    if direction == "forward"
                    else -pwm
                )

                result = mcu_service.set_motor_pwm(
                    motor_id,
                    signed_pwm
                )

                return create_command_ack(
                    command,
                    True,
                    {
                        **result,
                        "motor_id": motor_id,
                        "applied_pwm": pwm,
                        "signed_pwm": signed_pwm,
                        "direction": (
                            direction
                            if pwm != 0
                            else "stopped"
                        )
                    }
                )

            # -----------------------------------------
            # 11.5 单轮线速度控制
            # -----------------------------------------

            if command == "pid.set_target_mmps":

                require_controller(sid)

                motor_id = payload.get("motor_id")

                target_mmps = payload.get("target_mmps")

                result = mcu_service.set_speed_target_mmps(
                    motor_id,
                    target_mmps
                )

                return create_command_ack(
                    command,
                    True,
                    {
                        **result,
                        "motor_id": motor_id,
                        "target_mmps": target_mmps
                    }
                )

            if command == "pid.set_targets_mmps":

                require_controller(sid)

                try:

                    result = mcu_service.set_speed_targets_mmps(
                        payload.get("m1_target_mmps"),
                        payload.get("m2_target_mmps")
                    )

                except Exception:

                    # RPC 超时或双轮启动失败时
                    # 尝试关闭驱动器并释放控制权
                    try:

                        disable_and_release()

                    except Exception:

                        logger.exception(
                            "Dual-wheel safety stop failed."
                        )

                    raise

                return create_command_ack(
                    command,
                    True,
                    result
                )

            if command == "pid.set_target":

                raise ValueError(
                    "Legacy RPM command is no longer supported. "
                    "Please refresh the WebUI."
                )

            # -----------------------------------------
            # 11.6 PID 参数
            # -----------------------------------------

            if command == "pid.set_gains":

                if motion_control.is_claimed():
                    require_controller(sid)

                motor_id = payload.get("motor_id")

                kp = payload.get("kp")
                ki = payload.get("ki")
                kd = payload.get("kd")

                result = mcu_service.set_speed_pid(
                    motor_id,
                    kp,
                    ki,
                    kd
                )

                return create_command_ack(
                    command,
                    True,
                    {
                        **result,
                        "motor_id": motor_id,
                        "kp": kp,
                        "ki": ki,
                        "kd": kd
                    }
                )

            # -----------------------------------------
            # 11.7 读取死区前馈
            # -----------------------------------------

            if command == "pid.get_deadzone_feedforward":

                result = mcu_service.get_deadzone_feedforward()

                return create_command_ack(
                    command,
                    True,
                    result
                )

            # -----------------------------------------
            # 11.8 设置死区前馈
            # -----------------------------------------

            if command == "pid.set_deadzone_feedforward":

                if motion_control.is_claimed():
                    require_controller(sid)

                counts = mcu_service.get_encoder_counts()

                if counts["driver_enabled"]:

                    raise RuntimeError(
                        "Disable motor driver before "
                        "changing feedforward parameters."
                    )

                m1_pwm = payload.get("m1_pwm")

                m2_pwm = payload.get("m2_pwm")

                result = mcu_service.set_deadzone_feedforward(
                    m1_pwm,
                    m2_pwm
                )

                return create_command_ack(
                    command,
                    True,
                    result
                )

            # -----------------------------------------
            # 11.9 差速底盘运动控制
            # -----------------------------------------

            if command == "chassis.set_velocity":

                require_controller(sid)

                linear_mmps = payload.get(
                    "linear_mmps"
                )

                angular_radps = payload.get(
                    "angular_radps"
                )

                result = mcu_service.set_chassis_velocity(
                    linear_mmps,
                    angular_radps,
                    payload.get("heading_hold", False)
                )

                return create_command_ack(
                    command,
                    True,
                    result
                )

            # -----------------------------------------
            # 11.10 底盘状态读取
            # -----------------------------------------

            if command == "chassis.set_heading_pid":

                if motion_control.is_claimed():
                    require_controller(sid)

                counts = mcu_service.get_encoder_counts()

                if counts["driver_enabled"]:
                    raise RuntimeError(
                        "Disable motor driver before tuning heading PID."
                    )

                result = mcu_service.set_heading_pid(
                    payload.get("kp"),
                    payload.get("ki"),
                    payload.get("kd")
                )

                return create_command_ack(
                    command,
                    True,
                    result
                )

            if command == "chassis.get_state":

                result = mcu_service.get_chassis_state()

                return create_command_ack(
                    command,
                    True,
                    result
                )

            # -----------------------------------------
            # 11.11 主动请求遥测
            # -----------------------------------------

            if command == "telemetry.request":

                counts = mcu_service.get_encoder_counts()

                speed = mcu_service.get_speed_snapshot()

                chassis = mcu_service.get_chassis_state()

                return create_command_ack(
                    command,
                    True,
                    build_motor_snapshot(
                        counts,
                        speed,
                        chassis
                    )
                )

            raise ValueError(
                f"Unsupported command: {command}"
            )

    except Exception as error:

        logger.warning(
            "Command failed: %s, error: %s",
            command,
            error
        )

        return create_command_ack(
            command,
            False,
            message=str(error)
        )


# =====================================================
# 12. 消息路由
# =====================================================

MESSAGE_HANDLERS = {
    "hello": handle_hello,
    "test": handle_test,
    "ping": handle_ping,
    "device.status.get": handle_device_status
}


def handle_command(sid, message):
    """
    @description : Socket.IO 消息统一入口
    @param sid : 客户端 ID
    @param message : 原始消息
    """

    handlers = {
        **MESSAGE_HANDLERS,

        "command": lambda request: (
            handle_motor_command(sid, request)
        ),

        "motion.heartbeat": lambda request: (
            handle_motion_heartbeat(sid, request)
        ),

        "motion.release": lambda request: (
            handle_motion_release(sid, request)
        )
    }

    response = dispatch_message(
        message,
        handlers
    )

    if response.get("type") == "motion.heartbeat.ack":
        return

    try:

        ui.send_message(
            MESSAGE_EVENT,
            response,
            room=sid
        )

    except Exception:

        logger.exception(
            "Failed to send response."
        )


# =====================================================
# 13. HTTP 健康检查
# =====================================================

def get_health():
    """
    @description : 获取应用及 MCU 健康状态
    @return : 系统健康信息
    """

    return {
        "success": True,
        "app": APP_NAME,
        "version": APP_VERSION,

        "protocol_version": PROTOCOL_VERSION,
        "mcu_rpc_version": MCU_RPC_VERSION,

        "transport": "socket.io",
        "port": WEBUI_PORT,

        "encoder_cpr": ENCODER_CPR,

        "wheel_diameter_mm": WHEEL_DIAMETER_MM,
        "wheel_base_mm": WHEEL_BASE_MM,

        "speed_unit": "mm/s",
        "angular_speed_unit": "rad/s",

        "max_target_mmps": MAX_TARGET_MMPS,

        "max_chassis_linear_mmps": MAX_CHASSIS_LINEAR_MMPS,

        "max_chassis_angular_radps": MAX_CHASSIS_ANGULAR_RADPS,

        "chassis_command_timeout_ms": (
            CHASSIS_COMMAND_TIMEOUT_MS
        ),

        "mcu_ready": mcu_service.is_ready(),

        "mcu": mcu_service.get_status()
    }


def get_chassis_status():
    """
    @description : 获取缓存的完整底盘状态
    """

    telemetry = _latest_telemetry

    if (
        telemetry is None
        or not mcu_service.is_ready()
        or time.monotonic() - _latest_telemetry_at > 0.5
    ):

        return {
            "success": False,
            "message": "Chassis telemetry unavailable or stale."
        }

    return {
        "success": True,
        "chassis": dict(telemetry["chassis"])
    }


# =====================================================
# 14. MCU 状态广播
# =====================================================

def get_imu_status():
    """
    @description : 获取缓存的 IMU 航向状态
    @return      : IMU 状态 HTTP 响应
    """

    telemetry = _latest_telemetry

    if (
        telemetry is None
        or not mcu_service.is_ready()
        or time.monotonic() - _latest_telemetry_at > 0.5
    ):
        return {
            "success": False,
            "message": "IMU telemetry unavailable or stale."
        }

    imu = telemetry.get("chassis", {}).get("imu")

    if not isinstance(imu, dict):
        return {
            "success": False,
            "message": "IMU snapshot unavailable."
        }

    return {
        "success": imu.get("valid") is True,
        "imu": dict(imu)
    }



def get_odom_status():
    """
    @description : 获取缓存的轮式里程计状态
    @return : 里程计 HTTP 响应
    """

    telemetry = _latest_telemetry

    if (
        telemetry is None
        or not mcu_service.is_ready()
        or time.monotonic() - _latest_telemetry_at > 0.5
    ):

        return {
            "success": False,
            "message": "Odometry telemetry unavailable or stale."
        }

    odom = telemetry.get(
        "chassis", {}
    ).get("odom")

    if not isinstance(odom, dict):

        return {
            "success": False,
            "message": "Wheel odometry snapshot unavailable."
        }

    return {
        "success": odom.get("valid") is True,

        "odom": dict(odom)
    }




def get_raw_odom_status():
    """
    @description : 获取 MCU 原始里程计快照
    """

    telemetry = _latest_telemetry

    if (
        telemetry is None
        or not mcu_service.is_ready()
        or time.monotonic() - _latest_telemetry_at > 0.5
    ):

        return {
            "success": False,
            "message": "Raw odometry unavailable or stale."
        }

    raw = telemetry.get(
        "chassis", {}
    ).get("raw_odom")

    if not isinstance(raw, dict):

        return {
            "success": False,
            "message": "Raw odometry unavailable."
        }

    return {
        "success": raw.get("valid") is True,
        "odom": dict(raw)
    }


def get_fused_odom_status():
    """
    @description : 获取缓存的 EKF 融合里程计
    @return : 融合里程计 HTTP 响应
    """

    telemetry = _latest_telemetry

    if (
        telemetry is None
        or not mcu_service.is_ready()
        or time.monotonic() - _latest_telemetry_at > 0.5
    ):

        return {
            "success": False,

            "message": (
                "Fused odometry telemetry unavailable or stale."
            )
        }

    fused = telemetry.get(
        "chassis", {}
    ).get("fused_odom")

    if not isinstance(fused, dict):

        return {
            "success": False,

            "message": (
                "Fused odometry snapshot unavailable."
            )
        }

    return {
        "success": fused.get("valid") is True,

        "odom": dict(fused)
    }


def publish_device_status(status):
    """
    @description : 广播 MCU 当前状态
    @param status : MCU 状态字典
    """

    global _last_status_log_key

    status_key = (
        status.get("status"),
        status.get("rpc_version"),
        status.get("motion_ready"),
        status.get("message")
    )

    if status_key != _last_status_log_key:

        logger.info(
            "MCU status: %s",
            status.get("message")
        )

        _last_status_log_key = status_key

    try:

        ui.send_message(
            MESSAGE_EVENT,
            create_device_status(status)
        )

    except Exception:

        logger.debug(
            "Unable to broadcast MCU status.",
            exc_info=True
        )


# =====================================================
# 15. 应用后台循环
# =====================================================

def get_lidar_policy():
    """
    @description : 根据底盘状态判断雷达读取模式
    @return      : 雷达允许状态、模式及暂停原因
    """

    driver = get_ros2_driver_state()

    motion = motion_control.get_status()

    reasons = []

    if not driver["mcu_ready"]:
        reasons.append("MCU尚未就绪")

    if not driver["telemetry_fresh"]:
        reasons.append("底盘遥测过期")

    if driver["fault"] is not False:
        reasons.append("驱动器故障或状态未知")

    if motion["fault"] is not None:
        reasons.append("运动控制安全故障")

    if _odom_reset_status["state"] == "pending":
        reasons.append("里程计正在重置")

    if not ros2_service.get_status()["connected"]:
        reasons.append("ROS2通信尚未连接")

    if reasons:

        return False, "paused", reasons

    # 原有静态读取条件保持不变。
    if motion["mode"] == "disabled":

        return (
            driver["ready_for_arm"],
            "static",
            list(driver["blocked_reasons"])
        )

    # 动态实验仅允许已经授权的ROS2控制。
    if not LIDAR_DYNAMIC_TEST:

        reasons.append("动态扫描实验尚未开启")

    elif motion["mode"] != "ros2":

        reasons.append("动态实验仅支持ROS2控制")

    elif not motion["control_acquired"]:

        reasons.append("ROS2尚未获取控制权")

    elif driver["enabled"] is not True:

        reasons.append("驱动器状态未确认")

    elif driver["control_mode"] not in (
        "none", "chassis"
    ):

        reasons.append("底盘控制模式不匹配")

    elif driver["waiting_for_stop"] is not False:

        reasons.append("底盘正在等待停止")

    elif (
        motion["heartbeat_age_ms"] is None
        or motion["heartbeat_age_ms"] > 150
    ):

        reasons.append("运动心跳余量不足")

    elif not (
        ros2_motion.status()["fresh_zero_seen"]
        or (
            navigation_motion.owns()
            and navigation_motion.zero_seen
        )
    ):

        reasons.append("尚未确认初始零速度指令")

    return (
        not reasons,
        "dynamic" if not reasons else "paused",
        reasons
    )


def update_lidar():
    """
    @description : 执行底盘优先的雷达读取调度
                 : 动态读取时不持有运动控制权锁
    """

    if not _control_lock.acquire(blocking=False):
        return

    try:

        eligible, mode, _ = get_lidar_policy()

        if mode != "dynamic":

            # 静态模式仍然与运动授权互斥。
            lidar_service.tick(eligible)

            return

    finally:

        _control_lock.release()

    # 动态读取阶段释放运动控制权锁。
    # 雷达RPC使用非阻塞低优先级申请。
    lidar_service.tick(
        eligible,
        dynamic=True
    )


def get_lidar_status():
    """
    @description : 获取雷达及RPC通信诊断状态
    @return      : 当前雷达模式及统计信息
    """

    with _control_lock:

        eligible, mode, reasons = get_lidar_policy()

        status = lidar_service.get_status()

        status["blocked_reasons"] = reasons

        status["eligible"] = eligible

        status["scan_mode"] = mode

        status["telemetry_mode"] = "unified_v1"

        status["rpc_scheduler"] = (
            mcu_service.get_rpc_scheduler_status()
        )

        return {
            "success": status["fault"] is None,
            "lidar": status
        }


def user_loop():
    """
    @description : MCU 探测、运动安全及实时遥测
    """

    global _next_mcu_probe_at
    global _last_telemetry_error_key
    global _latest_telemetry
    global _latest_telemetry_at

    cycle_started = time.monotonic()

    expire_odom_reset()

    check_controller_timeout()

    # -----------------------------------------
    # 15.1 定期检测 MCU 通信
    # -----------------------------------------

    if cycle_started >= _next_mcu_probe_at:

        try:

            status = mcu_service.probe()

        except Exception:

            logger.exception("MCU probe failed.")

            status = mcu_service.get_status()

        publish_device_status(status)

        _next_mcu_probe_at = (
            time.monotonic() + MCU_PROBE_INTERVAL
        )

    # -----------------------------------------
    # 15.2 读取实时遥测
    # -----------------------------------------

    if mcu_service.is_ready():

        try:

            # 一次RPC获取编码器、轮速及底盘状态。
            # 保留原有遥测字段和业务层接口。

            unified = mcu_service.get_unified_telemetry()

            counts = unified["counts"]

            speed = unified["speed"]

            chassis = unified["chassis"]

            # 使用底盘快照接收时间进行 EKF 更新

            chassis_timestamp = time.monotonic()
            chassis_stamp_ns = time.time_ns()

            telemetry = build_telemetry(
                counts,
                speed,
                chassis
            )

            # 更新轮式里程计与 IMU 融合状态

            update_odom_origin(
                telemetry,
                chassis,
                chassis_timestamp
            )

            # 缓存完整遥测数据

            _latest_telemetry = telemetry

            _latest_telemetry_at = chassis_timestamp

            ros2_service.publish_telemetry(
                telemetry,
                chassis_stamp_ns
            )

            _last_telemetry_error_key = None

        except Exception as error:

            error_key = type(error).__name__

            if error_key != _last_telemetry_error_key:

                logger.warning(
                    "Telemetry failed: %s",
                    error
                )

                _last_telemetry_error_key = error_key

            encoder_telemetry_service.reset()

            # 确认 MCU 已不可用时，停止融合。
            # 短暂读取失败由 EKF 自身的时间间隔检查处理。

            if not mcu_service.is_ready():

                invalidate_fused_odom(
                    "mcu_not_ready"
                )

            _latest_telemetry = None

            check_controller_timeout()

            publish_device_status(
                mcu_service.get_status()
            )

        else:

            try:

                ui.send_message(
                    MESSAGE_EVENT,
                    create_message(
                        "encoder.telemetry",
                        telemetry
                    )
                )

            except Exception:

                logger.debug(
                    "Telemetry broadcast failed.",
                    exc_info=True
                )

    else:

        encoder_telemetry_service.reset()

        invalidate_fused_odom(
            "mcu_not_ready"
        )

        _latest_telemetry = None

        check_controller_timeout()

    # -----------------------------------------
    # 15.3 控制遥测刷新频率
    # -----------------------------------------

    # 处理手柄实体授权。
    process_joy_arm_request()

    # 底盘及IMU遥测优先，雷达在其后读取。
    update_lidar()

    elapsed = time.monotonic() - cycle_started

    remaining = TELEMETRY_INTERVAL - elapsed

    if remaining > 0:
        time.sleep(remaining)


# =====================================================
# 16. 应用初始化
# =====================================================

def get_ros2_status():
    """获取 ROS 2 通信服务状态。"""
    return {
        "success": True,
        "ros2": ros2_service.get_status()
    }


def get_ros2_driver_state():

    data = _latest_telemetry

    fresh = (
        data is not None
        and 0 <= time.monotonic() - _latest_telemetry_at < 0.5
    )

    data = data if fresh else {}

    chassis = data.get("chassis", {})

    mcu_ready = mcu_service.is_ready()

    reasons = []

    if not fresh:
        reasons.append("MCU 遥测无效或超时")

    if not mcu_ready:
        reasons.append("MCU 尚未就绪")

    if fresh:

        if data.get("driver_enabled") is not False:
            reasons.append("电机驱动器尚未关闭")

        if data.get("driver_fault") is not False:
            reasons.append("驱动器存在故障或状态未知")

        if data.get("control_mode") != "none":
            reasons.append("底盘控制模式尚未退出")

        if chassis.get("waiting_for_stop") is not False:
            reasons.append("正在等待底盘完全停止")

    if _odom_reset_status["state"] == "pending":
        reasons.append("里程计正在重置")

    return {
        "telemetry_fresh": fresh,

        # 最近一次底盘遥测接收时间。
        "telemetry_at": (
            _latest_telemetry_at if fresh else None
        ),

        # 双轮实际速度，单位mm/s。
        "right_mmps": data.get(
            "motors", {}
        ).get("M1", {}).get("actual_mmps"),

        "left_mmps": data.get(
            "motors", {}
        ).get("M2", {}).get("actual_mmps"),

        "mcu_ready": mcu_ready,
        "enabled": data.get("driver_enabled"),
        "fault": data.get("driver_fault"),
        "control_mode": data.get("control_mode"),
        "waiting_for_stop": chassis.get("waiting_for_stop"),
        "ready_for_arm": not reasons,
        "blocked_reasons": reasons
    }


def invalidate_joy_press():
    """
    @description : 使停止前的实体按键授权失效
    """

    global _joy_arm_after_ns

    _joy_arm_after_ns = time.time_ns()


def set_motion_source(payload: dict):
    """
    @description : 切换底盘控制源，先停车再切换
    @param payload : 控制源及授权代次
    @return : 切换结果
    """

    global _ros2_arm_epoch
    global _joy_feedback

    if not isinstance(payload, dict):

        return {
            "success": False,
            "message": "Invalid request"
        }

    source = payload.get("source")

    if source not in ("joystick", "keyboard"):

        return {
            "success": False,
            "message": "无效控制源"
        }

    with _control_lock:

        if payload.get("arm_epoch") != _ros2_arm_epoch:

            return {
                "success": False,
                "message": "状态已变化，请重新选择控制源"
            }

        if source == ros2_service.control_source:

            return {
                "success": True,
                "control_source": source
            }

        _ros2_arm_epoch += 1

        invalidate_joy_press()

        try:

            # 必须完成原有控制权释放流程。
            motion_control.disable_and_release(
                "control_source_changed"
            )

            ros2_service.set_control_source(source)

            invalidate_joy_press()

            _joy_feedback = (
                "请松开使能键，回中后重新长按"
                if source == "joystick"
                else "键盘控制模式"
            )

            return {
                "success": True,
                "control_source": source
            }

        except Exception as error:

            return {
                "success": False,
                "message": str(error)
            }


def process_joy_arm_request():
    """
    @description : 处理实体手柄长按授权
    """

    global _joy_press_seen
    global _joy_feedback

    with _control_lock:

        if _slam_busy:

            invalidate_joy_press()
            return

        if ros2_service.control_source != "joystick":
            return

        # 已有控制权时持续废弃旧授权请求。
        if motion_control.is_claimed():

            invalidate_joy_press()
            return

        cmd = ros2_service.get_joy_control()

        if cmd is None:

            _joy_feedback = "等待有效手柄输入"
            return

        if not cmd["arm_ready"]:

            _joy_feedback = "摇杆回中，长按使能键"
            return

        press = cmd["press_ns"]

        if type(press) is not int:
            return

        if press <= _joy_arm_after_ns:
            return

        if press == _joy_press_seen:
            return

        if cmd["state"] != "ACTIVE":
            return

        if cmd["stamp_ns"] - press < 1000000000:
            return

        if cmd["linear_mmps"] != 0 or cmd["angular_radps"] != 0:
            return

        if not get_ros2_driver_state()["ready_for_arm"]:

            _joy_feedback = "等待底盘就绪"
            return

        # 每次实体长按只尝试一次授权。
        _joy_press_seen = press

        result = _arm_ros2_motion({
            "confirm": True,
            "arm_epoch": _ros2_arm_epoch
        })

        _joy_feedback = (
            "手柄授权成功"
            if result.get("success")
            else result.get("message", "手柄授权失败")
        )

        logger.info("Joystick: %s", _joy_feedback)


def arm_ros2_motion(payload: dict):
    """
    @description : 网页ROS2授权接口
    """

    with _control_lock:

        if ros2_service.control_source != "keyboard":

            return {
                "success": False,
                "message": "手柄模式请使用实体使能键授权"
            }

        return _arm_ros2_motion(payload)


def get_motion_status():

    with _control_lock:

        return {
            "success": True,
            "motion": motion_control.get_status(),
            "ros2_motion": ros2_motion.status(),
            "ros2": ros2_service.get_status(),
            "driver": get_ros2_driver_state(),
            "arm_epoch": _ros2_arm_epoch,
            "control_source": ros2_service.control_source,
            "controller_arm_feedback": _joy_feedback
        }


def _arm_ros2_motion(payload: dict):

    global _ros2_arm_epoch

    with _control_lock:

        if _slam_busy:
            return {
                "success": False,
                "message": "SLAM操作正在执行"
            }

        if (
            not isinstance(payload, dict)
            or payload.get("confirm") is not True
        ):

            return {
                "success": False,
                "message": "Explicit authorization required."
            }

        epoch = payload.get("arm_epoch")

        if (
            type(epoch) is not int
            or epoch != _ros2_arm_epoch
        ):

            return {
                "success": False,
                "message": "Authorization expired. Refresh status."
            }

        # 消费本次授权代次。
        # 拒绝重复提交或停止前发出的旧请求。

        _ros2_arm_epoch += 1
        invalidate_joy_press()

        if _odom_reset_status["state"] == "pending":

            return {
                "success": False,
                "message": "Odometry reset pending."
            }

        if motion_control.is_claimed():

            return {
                "success": False,
                "message": "Release existing motion control first."
            }

        if not ros2_motion.status()["worker_running"]:

            return {
                "success": False,
                "message": "ROS2 motion worker is not running."
            }

        if not get_ros2_driver_state()["ready_for_arm"]:

            return {
                "success": False,
                "message": "Driver is not ready for ROS2 authorization."
            }

        try:

            return {
                "success": True,
                "ros2_motion": ros2_motion.arm()
            }

        except Exception as error:

            return {
                "success": False,
                "message": str(error)
            }


def disarm_ros2_motion(payload: dict):

    global _ros2_arm_epoch

    with _control_lock:

        # 撤销尚未执行的旧授权请求。

        _ros2_arm_epoch += 1
        invalidate_joy_press()

        try:

            if navigation_motion.owns():

                navigation_motion.stop_task(
                    "用户请求底盘停车"
                )

            if motion_control.get_status()["mode"] in ("fault", "webui"):

                motion_control.disable_and_release(
                    "manual_fault_recovery"
                )

            return {
                "success": True,
                "ros2_motion": ros2_motion.disarm()
            }

        except Exception as error:

            return {
                "success": False,
                "message": str(error)
            }


def get_navigation_status():
    """
    @description : 获取导航任务及授权状态
    """

    with _control_lock:

        return {
            "success": True,
            "arm_epoch": _ros2_arm_epoch,
            **navigation_motion.status()
        }


def start_navigation(payload: dict):
    """
    @description : 显式授权自主导航
    @param payload : 路径ID及授权代次
    """

    global _ros2_arm_epoch

    if (
        not isinstance(payload, dict)
        or payload.get("confirm") is not True
    ):

        return {
            "success": False,
            "message": "需要明确确认导航启动"
        }

    with _control_lock:

        revision = _slam_revision

        if (
            _slam_busy
            or motion_control.is_claimed()
            or payload.get("arm_epoch") != _ros2_arm_epoch
        ):

            return {
                "success": False,
                "message": "授权状态变化，请停车后重试"
            }

    try:

        snapshot = navigation_motion.read_snapshot()

        with _control_lock:

            if (
                _slam_busy
                or revision != _slam_revision
                or motion_control.is_claimed()
                or payload.get("arm_epoch") != _ros2_arm_epoch
                or not get_ros2_driver_state()["ready_for_arm"]
                or _latest_telemetry is None
            ):

                raise RuntimeError("底盘或地图状态发生变化")

            raw = _latest_telemetry.get(
                "chassis", {}
            ).get("raw_odom")

            reason = can_reset_odom(
                _latest_telemetry,
                raw
            )

            if reason:

                raise RuntimeError(reason)

            _ros2_arm_epoch += 1

            invalidate_joy_press()

            token = navigation_motion.start_task(
                snapshot,
                payload.get("plan_id")
            )

            return {
                "success": True,
                "token": token,
                **navigation_motion.status()
            }

    except Exception as error:

        return {
            "success": False,
            "message": str(error)
        }


def stop_navigation(payload: dict):
    """
    @description : 停止当前导航任务
    """

    global _ros2_arm_epoch

    with _control_lock:

        _ros2_arm_epoch += 1

        invalidate_joy_press()

        try:

            navigation_motion.stop_task(
                "用户停止导航"
            )

            return {
                "success": True,
                **navigation_motion.status()
            }

        except Exception as error:

            return {
                "success": False,
                "message": str(error)
            }


def navigation_heartbeat(payload: dict):
    """
    @description : 更新自主导航网页心跳
    """

    if not isinstance(payload, dict):

        return {"success": False}

    return {
        "success": navigation_motion.heartbeat(
            payload.get("token"),
            payload.get("sequence")
        )
    }


def handle_slam_action(payload: dict):
    """
    @description : 执行地图管理操作
                 : 操作期间禁止新的底盘授权
    """

    global _slam_busy
    global _slam_revision
    global _slam_may_be_active
    global _ros2_arm_epoch

    if not isinstance(payload, dict):

        return {
            "success": False,
            "message": "Invalid request"
        }

    action = payload.get("action")

    if action not in (
        "start", "stop", "save", "preview", "load",
        "manual_open", "manual_close", "manual_pose",
        "nav_plan", "nav_clear"
    ):

        return {
            "success": False,
            "message": "无效SLAM操作"
        }

    with _control_lock:

        if _slam_busy:

            return {
                "success": False,
                "message": "已有SLAM操作正在执行"
            }

        if navigation_motion.owns():

            return {
                "success": False,
                "message": "请先停止自主导航"
            }

        # 启动、保存、加载地图前必须确认底盘静止。
        if action in (
            "start", "save", "load",
            "manual_open", "manual_close", "manual_pose",
            "nav_plan"
        ):

            if (
                not get_ros2_driver_state()["ready_for_arm"]
                or motion_control.is_claimed()
                or _latest_telemetry is None
            ):

                return {
                    "success": False,
                    "message": "请先停车并撤销运动授权"
                }

            raw = _latest_telemetry.get(
                "chassis", {}
            ).get("raw_odom")

            reason = can_reset_odom(
                _latest_telemetry,
                raw
            )

            if reason:

                return {
                    "success": False,
                    "message": reason
                }

        _slam_busy = True
        _slam_revision += 1

        _ros2_arm_epoch += 1
        invalidate_joy_press()

        if action in ("start", "load", "manual_open"):

            _slam_may_be_active = True

    try:

        # 不持有运动控制锁等待SLAM服务，
        # 避免阻塞MCU遥测和安全停止指令。
        result = slam_web.action(payload)

        with _control_lock:

            if result.get("success"):

                _slam_may_be_active = bool(
                    result.get("running")
                    or result.get("manual_active")
                )

        return result

    finally:

        with _control_lock:

            _slam_busy = False
            _slam_revision += 1

            invalidate_joy_press()




# SYSTEM_LOGGER_V1

def sample_system_log_states():
    """
    @description : 读取现有服务缓存状态
                 : 不执行硬件RPC或运动命令
    @return : 各模块状态变化及诊断上下文
    """

    states = {}

    # 控制锁被占用时立即跳过，避免等待运动控制。
    if _control_lock.acquire(blocking=False):

        try:

            motion = motion_control.get_status()

            data = _latest_telemetry

            fresh = (
                data is not None
                and 0 <= time.monotonic()
                    - _latest_telemetry_at < 0.5
            )

            chassis = (
                data.get("chassis", {})
                if fresh else {}
            )

            states["MOTION"] = (
                "ERROR" if motion.get("fault") else "INFO",
                "运动控制：{} / {}".format(
                    motion.get("mode"),
                    motion.get("last_reason")
                ),
                {
                    "source": motion.get("source"),
                    "control_acquired": motion.get(
                        "control_acquired"
                    ),
                    "fault": motion.get("fault"),
                    "driver_enabled": (
                        data.get("driver_enabled")
                        if fresh else None
                    ),
                    "waiting_for_stop": chassis.get(
                        "waiting_for_stop"
                    ),
                    "linear_mmps": chassis.get(
                        "actual_linear_mmps"
                    ),
                    "angular_radps": chassis.get(
                        "actual_angular_radps"
                    )
                }
            )

            phase = navigation_motion.phase
            reason = navigation_motion.reason

            states["NAVIGATION"] = (
                "ERROR" if phase == "fault" else "INFO",
                f"导航状态：{phase} / {reason}",
                {
                    "linear_mmps":
                        navigation_motion.linear_mmps,
                    "angular_radps":
                        navigation_motion.angular_radps
                }
            )

            states["MCU"] = (
                "INFO" if fresh else "WARNING",
                "MCU遥测有效" if fresh else "MCU遥测不可用",
                {}
            )

            imu_valid = (
                chassis.get("imu", {}).get("valid") is True
            )

            states["IMU"] = (
                "INFO" if imu_valid else "WARNING",
                "IMU数据有效" if imu_valid else "IMU数据不可用",
                {}
            )

        finally:

            _control_lock.release()

    ros = ros2_service.get_status()

    states["ROS2"] = (
        "INFO" if ros.get("connected") else "WARNING",
        "ROS2 Bridge 已连接"
        if ros.get("connected")
        else "ROS2 Bridge 未连接",
        {
            "generation": ros.get("generation"),
            "last_error": ros.get("last_error")
        }
    )

    states["CONTROL_SOURCE"] = (
        "INFO",
        f"控制方式：{ros2_service.control_source}",
        {}
    )

    lidar = lidar_service.get_status()

    states["LIDAR"] = (
        "ERROR" if lidar.get("fault") else "INFO",
        "雷达状态：{} / {}".format(
            lidar.get("status"),
            lidar.get("fault") or "无故障"
        ),
        {"fault": lidar.get("fault")}
    )

    vision = vision_service.status()

    states["VISION"] = (
        "ERROR" if vision.get("error") else "INFO",
        (
            "视觉初始化异常：" + str(vision["error"])
            if vision.get("error")
            else "视觉检测器已初始化"
            if vision.get("initialized")
            else "视觉检测器未初始化"
        ),
        {"camera": vision.get("camera_device")}
    )

    return states


def initialize_webui():
    """
    @description : 注册 WebUI 事件及 HTTP 接口
    """

    ui.expose_api(
        "GET", "/api/slam/status", slam_web.status
    )

    ui.expose_api(
        "GET", "/api/slam/map", slam_web.get_map
    )

    ui.expose_api(
        "POST", "/api/slam/action", handle_slam_action
    )

    ui.expose_api("GET", "/api/ros2/status", get_ros2_status)

    ui.expose_api(
        "GET",
        "/api/lidar/status",
        get_lidar_status
    )

    ui.expose_api("GET", "/api/motion/status", get_motion_status)

    ui.expose_api(
        "GET",
        "/api/vision/status",
        vision_service.status
    )

    ui.expose_api(
        "POST",
        "/api/vision/confidence",
        vision_service.set_confidence
    )

    ui.expose_api(
        "GET", "/api/navigation/status",
        get_navigation_status
    )

    ui.expose_api(
        "POST", "/api/navigation/start",
        start_navigation
    )

    ui.expose_api(
        "POST", "/api/navigation/stop",
        stop_navigation
    )

    ui.expose_api(
        "POST", "/api/navigation/heartbeat",
        navigation_heartbeat
    )

    ui.expose_api(
        "POST",
        "/api/motion/source",
        set_motion_source
    )

    ui.expose_api(
        "POST",
        "/api/motion/ros2/arm",
        arm_ros2_motion
    )

    ui.expose_api(
        "POST",
        "/api/motion/ros2/disarm",
        disarm_ros2_motion
    )

    ui.on_connect(handle_connect)

    ui.on_disconnect(handle_disconnect)

    ui.on_message(
        COMMAND_EVENT,
        handle_command
    )

    ui.expose_api(
        "GET",
        "/api/health",
        get_health
    )

    ui.expose_api(
        "GET",
        "/api/chassis",
        get_chassis_status
    )

    ui.expose_api(
        "GET",
        "/api/imu",
        get_imu_status
    )

    ui.expose_api(
        "GET",
        "/api/odom",
        get_odom_status
    )

    ui.expose_api(
        "GET",
        "/api/odom/fused",
        get_fused_odom_status
    )

    ui.expose_api(
        "GET",
        "/api/odom/raw",
        get_raw_odom_status
    )

    ui.expose_api(
        "POST",
        "/api/odom/reset",
        request_odom_reset
    )


def initialize_application():
    """
    @description : 初始化 Motor PID Lab
    """

    logging.basicConfig(
        level=logging.INFO,
        format=(
            "%(asctime)s "
            "%(levelname)s "
            "[%(name)s] "
            "%(message)s"
        )
    )

    system_logs.start(sample_system_log_states)

    ui.expose_api(
        "POST",
        "/api/logs/query",
        system_logs.query
    )

    initialize_webui()

    logger.info(
        "Starting %s v%s",
        APP_NAME,
        APP_VERSION
    )

    logger.info(
        "WebUI port: %s",
        WEBUI_PORT
    )

    logger.info(
        "MCU RPC version: %s",
        MCU_RPC_VERSION
    )

    logger.info(
        "Encoder CPR: %s",
        ENCODER_CPR
    )

    logger.info(
        "Wheel diameter: %.1f mm",
        WHEEL_DIAMETER_MM
    )

    logger.info(
        "Wheel base: %.1f mm",
        WHEEL_BASE_MM
    )

    logger.info(
        "Chassis command timeout: %s ms",
        CHASSIS_COMMAND_TIMEOUT_MS
    )

    logger.info("Primary speed unit: mm/s")

    logger.info("Angular speed unit: rad/s")


# =====================================================
# 17. 应用入口
# =====================================================

def main():
    """
    @description : 启动 Motor PID Lab
    """

    initialize_application()

    ros2_service.start()

    try:
        ros2_motion.start()

        navigation_motion.start()
        App.run(
            user_loop=user_loop
        )
    finally:

        try:
            try:

                navigation_motion.shutdown()

            finally:

                ros2_motion.stop()
        finally:
            shutdown_motion()


def shutdown_motion():
    try:

        if motion_control.is_claimed():

            motion_control.disable_and_release(
                "application_shutdown"
            )

    except Exception:

        logger.exception("Shutdown safety stop failed.")

    finally:

        ros2_service.stop()


if __name__ == "__main__":

    main()
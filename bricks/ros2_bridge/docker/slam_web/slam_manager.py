"""
@description : UNO Q SLAM地图管理服务
             : 管理建图进程、实时地图及历史地图
"""

import base64
import json
import math
import re
import shutil
import signal
import subprocess
import tempfile
import threading
import time

from datetime import datetime
from pathlib import Path
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import yaml
import rclpy

from rclpy.node import Node
from rclpy.time import Time

from tf2_ros import (
    Buffer,
    TransformListener,
    TransformException
)
from rclpy.signals import SignalHandlerOptions
from rclpy.qos import (
    QoSProfile,
    ReliabilityPolicy,
    DurabilityPolicy
)

from nav_msgs.msg import OccupancyGrid
from lifecycle_msgs.srv import GetState
from slam_toolbox.srv import SaveMap, SerializePoseGraph


MAP_ROOT = Path("/maps")

SLAM_CONFIG = Path("/opt/uno_q_slam/config/slam.yaml")

HTTP_PORT = 8091

MAX_MAP_CELLS = 2000000

MAP_FILES = (
    "map.yaml",
    "map.pgm",
    "map.posegraph",
    "map.data"
)

SHUTDOWN = threading.Event()


def yaw_from_quaternion(q):
    """
    @description : 四元数转换为平面航向角
    @param q : ROS四元数
    @return : 航向角，单位rad
    """

    return math.atan2(
        2.0 * (q.w * q.z + q.x * q.y),
        1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    )


from manual_map import ManualMapMixin


from path_planner import NavigationPlannerMixin


class SlamManager(
    NavigationPlannerMixin,
    ManualMapMixin,
    Node
):

    def __init__(self):
        """
        @description : 初始化SLAM管理器及地图订阅
        """

        super().__init__("uno_q_slam_manager")

        self.action_lock = threading.Lock()
        self.data_lock = threading.RLock()

        self.process = None
        self.params_dir = None

        self.phase = "idle"
        self.last_error = None

        self.selected_map = None
        self.accept_map = False

        self.map_data = None
        self.map_at = None
        self.pose = None
        self.pose_at = None

        self.load_failed = False

        self.init_manual_map()

        self.init_navigation_planner()

        MAP_ROOT.mkdir(parents=True, exist_ok=True)

        map_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL
        )

        self.create_subscription(
            OccupancyGrid,
            "/map",
            self.on_map,
            map_qos
        )

        # 使用TF获取机器人在地图中的实际位姿。
        self.tf_buffer = Buffer(node=self)

        self.tf_listener = TransformListener(
            self.tf_buffer,
            self,
            spin_thread=False
        )

        # 当前建图会话的起始时间，避免使用旧位姿。
        self.pose_epoch_ns = 0

        # 以10Hz查询最新机器人位姿。
        self.pose_timer = self.create_timer(
            0.1,
            self.update_tf_pose
        )

        self.state_client = self.create_client(
            GetState,
            "/slam_toolbox/get_state"
        )

        self.save_client = self.create_client(
            SaveMap,
            "/slam_toolbox/save_map"
        )

        self.serialize_client = self.create_client(
            SerializePoseGraph,
            "/slam_toolbox/serialize_map"
        )

        self.get_logger().info(
            "SLAM manager ready. Mapping is not started."
        )

    def on_map(self, msg):
        """
        @description : 缓存真实ROS2占据栅格地图
        @param msg : OccupancyGrid消息
        """

        if not self.accept_map:
            return

        w = int(msg.info.width)
        h = int(msg.info.height)

        if (
            w <= 0
            or h <= 0
            or w * h > MAX_MAP_CELLS
            or len(msg.data) != w * h
        ):
            return

        if not any(value >= 0 for value in msg.data):
            return

        # ROS栅格原点位于左下角。
        # 转换为浏览器图像时执行Y轴翻转。
        pixels = bytes(
            205 if value < 0
            else round(255 * (1 - min(value, 100) / 100))
            for y in range(h - 1, -1, -1)
            for value in msg.data[y * w:(y + 1) * w]
        )

        origin = msg.info.origin

        data = {
            "kind": "live",
            "width": w,
            "height": h,
            "resolution": float(msg.info.resolution),
            "frame_id": msg.header.frame_id,
            "origin": [
                origin.position.x,
                origin.position.y,
                yaw_from_quaternion(origin.orientation)
            ],
            "gray": base64.b64encode(pixels).decode("ascii")
        }

        with self.data_lock:

            if self.accept_map:

                self.map_data = data
                self.map_at = time.monotonic()

    def update_tf_pose(self):
        """
        @description : 查询机器人在map坐标系下的位姿
                     : 静止时持续更新位置及航向
                     : TF暂时不可用时保留最后有效位姿
        """

        with self.data_lock:

            if self.manual_active():

                self.update_manual_pose()
                return

            if not self.accept_map or not self.running():
                return

            try:

                transform = self.tf_buffer.lookup_transform(
                    "map",
                    "base_footprint",
                    Time()
                )

            except TransformException:

                return

            stamp_ns = (
                transform.header.stamp.sec * 1000000000
                + transform.header.stamp.nanosec
            )

            # 拒绝上一轮建图遗留的TF数据。
            if stamp_ns < self.pose_epoch_ns:
                return

            now_ns = self.get_clock().now().nanoseconds

            age_s = (
                now_ns - stamp_ns
            ) / 1000000000.0

            # 拒绝明显过期或异常的时间戳。
            if not -0.5 <= age_s <= 2.0:
                return

            translation = transform.transform.translation

            rotation = transform.transform.rotation

            values = [
                float(translation.x),
                float(translation.y),
                yaw_from_quaternion(rotation)
            ]

            if not all(math.isfinite(x) for x in values):
                return

            self.pose = {
                "frame_id": "map",
                "value": values
            }

            # 使用TF实际采样时间计算位姿年龄，
            # 避免重复查询旧TF时错误刷新有效期。
            self.pose_at = (
                time.monotonic() - max(0.0, age_s)
            )


    def call_service(self, client, request, timeout=20.0):
        """
        @description : 调用ROS2服务并等待有限时间
        @param client : ROS2服务客户端
        @param request : 服务请求
        @param timeout : 超时时间，单位s
        @return : 服务响应
        """

        if not client.wait_for_service(timeout_sec=3.0):
            raise RuntimeError("SLAM服务尚未就绪")

        future = client.call_async(request)

        deadline = time.monotonic() + timeout

        while not future.done():

            if SHUTDOWN.is_set() or time.monotonic() >= deadline:

                future.cancel()

                raise RuntimeError("SLAM服务响应超时")

            time.sleep(0.05)

        return future.result()

    def map_path(self, name):
        """
        @description : 校验地图名称及存储路径
        @param name : 地图目录名称
        @return : 地图绝对路径
        """

        if not isinstance(name, str) or not re.fullmatch(
            r"[A-Za-z0-9_-]{1,64}", name
        ):
            raise ValueError(
                "地图名称只能使用英文、数字、下划线和连字符"
            )

        path = MAP_ROOT / name

        if path.is_symlink() or path.resolve().parent != MAP_ROOT.resolve():
            raise ValueError("Invalid map path")

        return path

    def raster_map(self, path):
        """
        @description : 检查二维地图文件是否有效
        @param path : 地图目录
        @return : true表示具备二维地图文件
        """

        return (
            path.is_dir()
            and not path.is_symlink()
            and all(
                (path / name).is_file()
                and not (path / name).is_symlink()
                and (path / name).stat().st_size > 0
                for name in ("map.yaml", "map.pgm")
            )
        )

    def complete_map(self, path):
        """
        @description : 判断地图文件是否完整
        @param path : 地图目录
        @return : true表示完整地图
        """

        return path.is_dir() and all(
            (path / name).is_file()
            and not (path / name).is_symlink()
            and (path / name).stat().st_size > 0
            for name in MAP_FILES
        )

    def list_maps(self):
        """
        @description : 获取当前App的历史地图列表
        @return : 地图信息列表
        """

        result = []

        for path in MAP_ROOT.iterdir():

            if path.is_symlink() or not re.fullmatch(
                r"[A-Za-z0-9_-]{1,64}", path.name
            ):
                continue

            if not self.raster_map(path):
                continue

            result.append({
                "name": path.name,
                "can_resume": self.complete_map(path),
                "size_bytes": sum(
                    (path / name).stat().st_size
                    for name in MAP_FILES
                    if (path / name).is_file()
                    and not (path / name).is_symlink()
                ),
                "updated_at": path.stat().st_mtime
            })

        return sorted(
            result,
            key=lambda item: item["updated_at"],
            reverse=True
        )

    def running(self):
        """
        @description : 检查受管理SLAM进程是否运行
        """

        return (
            self.process is not None
            and self.process.poll() is None
        )

    def read_process_log(self, process):
        """
        @description : 转发SLAM日志并记录地图读取失败
        @param process : SLAM启动进程
        """

        for line in process.stdout:

            print("[SLAM]", line.rstrip(), flush=True)

            lower = line.lower()

            if (
                "failed to read" in lower
                or "failed to deserialize" in lower
            ):
                self.load_failed = True

    def start_mapping(self, name=None):
        """
        @description : 启动新建图或历史位姿图续建
        @param name : 历史地图名称，None表示新建图
        """

        if self.running():
            raise RuntimeError("请先停止当前建图")

        if self.count_publishers("/map") > 0:
            raise RuntimeError("检测到其他地图发布节点")

        if not SLAM_CONFIG.is_file():
            raise RuntimeError("SLAM参数文件不存在")

        path = None

        if name is not None:

            path = self.map_path(name)

            if not self.complete_map(path):
                raise RuntimeError("历史地图文件不完整")

        # 始终复用已验证的原有SLAM参数。
        config = yaml.safe_load(
            SLAM_CONFIG.read_text()
        )

        params = config["slam_toolbox"]["ros__parameters"]

        params["mode"] = "mapping"

        params.pop("map_file_name", None)
        params.pop("map_start_pose", None)
        params.pop("map_start_at_dock", None)

        if path is not None:

            params["map_file_name"] = str(path / "map")
            params["map_start_at_dock"] = True

        self.params_dir = tempfile.TemporaryDirectory(
            prefix="uno-q-slam-"
        )

        params_file = Path(self.params_dir.name) / "slam.yaml"

        params_file.write_text(
            yaml.safe_dump(config, sort_keys=False)
        )

        with self.data_lock:

            self.map_data = None
            self.map_at = None
            self.pose = None
            self.pose_at = None

            # 新建图会话不得沿用上一张地图的TF。
            self.tf_buffer.clear()

            self.pose_epoch_ns = (
                self.get_clock().now().nanoseconds
            )

            self.accept_map = True
            self.load_failed = False

            self.selected_map = name

            self.phase = (
                "loading" if name else "starting"
            )

        try:

            self.process = subprocess.Popen(
                [
                    "ros2", "launch",
                    "slam_toolbox",
                    "online_async_launch.py",
                    "use_sim_time:=false",
                    "autostart:=true",
                    "use_lifecycle_manager:=false",
                    f"slam_params_file:={params_file}"
                ],
                stdout=subprocess.PIPE,
                stderr=subprocess.STDOUT,
                text=True,
                bufsize=1,
                start_new_session=True
            )

            threading.Thread(
                target=self.read_process_log,
                args=(self.process,),
                daemon=True
            ).start()

            # 确认生命周期节点实际进入ACTIVE。
            deadline = time.monotonic() + 25.0

            active = False

            while time.monotonic() < deadline:

                if not self.running():
                    raise RuntimeError("SLAM进程退出")

                if self.load_failed:
                    raise RuntimeError("历史位姿图读取失败")

                if self.state_client.service_is_ready():

                    try:

                        response = self.call_service(
                            self.state_client,
                            GetState.Request(),
                            timeout=2.0
                        )

                        if response.current_state.id == 3:

                            active = True
                            break

                    except RuntimeError:
                        pass

                if SHUTDOWN.is_set():
                    raise RuntimeError("App正在关闭")

                time.sleep(0.2)

            if not active:
                raise RuntimeError("SLAM节点未进入ACTIVE")

            self.phase = "mapping"

        except Exception:

            self.stop_mapping()
            raise

    def stop_mapping(self):
        """
        @description : 停止受管理的SLAM进程
                     : 不停止底盘、雷达及手柄节点
        """

        self.accept_map = False

        process = self.process

        if process is not None and process.poll() is None:

            import os

            try:

                os.killpg(process.pid, signal.SIGINT)

                process.wait(timeout=5)

            except subprocess.TimeoutExpired:

                os.killpg(process.pid, signal.SIGTERM)

                try:

                    process.wait(timeout=3)

                except subprocess.TimeoutExpired:

                    os.killpg(process.pid, signal.SIGKILL)
                    process.wait(timeout=2)

            except ProcessLookupError:
                pass

        self.process = None

        if self.params_dir is not None:

            self.params_dir.cleanup()
            self.params_dir = None

        with self.data_lock:

            if self.map_data is not None:

                self.map_data["kind"] = "frozen"

            self.pose = None
            self.pose_at = None

            self.phase = "idle"

    def save_map(self, name):
        """
        @description : 保存栅格地图及SLAM位姿图
        @param name : 地图名称
        @return : 已保存地图目录名称
        """

        if not self.running() or self.phase != "mapping":
            raise RuntimeError("请先启动建图")

        with self.data_lock:

            if (
                self.map_data is None
                or self.map_at is None
                or time.monotonic() - self.map_at > 8.0
            ):
                raise RuntimeError("当前没有有效地图")

        if not name:

            name = datetime.now().strftime(
                "room_%Y%m%d_%H%M%S"
            )

        target = self.map_path(name)

        if target.exists():
            raise RuntimeError("地图名称已存在")

        # 临时目录保存成功后再整体归档。
        staging = Path(tempfile.mkdtemp(
            prefix=".pending_",
            dir=MAP_ROOT
        ))

        try:

            prefix = str(staging / "map")

            request = SaveMap.Request()
            request.name.data = prefix

            result = self.call_service(
                self.save_client,
                request,
                timeout=25.0
            )

            if result.result != 0:
                raise RuntimeError(
                    f"栅格地图保存失败: {result.result}"
                )

            request = SerializePoseGraph.Request()
            request.filename = prefix

            result = self.call_service(
                self.serialize_client,
                request,
                timeout=25.0
            )

            if result.result != 0:
                raise RuntimeError(
                    f"位姿图保存失败: {result.result}"
                )

            if not self.complete_map(staging):
                raise RuntimeError("地图文件保存不完整")

            meta_path = staging / "map.yaml"

            meta = yaml.safe_load(
                meta_path.read_text()
            )

            # 使用相对路径，便于地图整体迁移。
            meta["image"] = "map.pgm"

            meta_path.write_text(
                yaml.safe_dump(meta, sort_keys=False)
            )

            if target.exists():
                raise RuntimeError("地图名称已存在")

            staging.rename(target)

            self.selected_map = name

            return name

        finally:

            if staging.exists():
                shutil.rmtree(staging)

    def preview_map(self, name):
        """
        @description : 加载历史PGM地图供网页预览
        @param name : 历史地图名称
        """

        if self.running():
            raise RuntimeError("请先停止当前建图")

        path = self.map_path(name)

        if not self.raster_map(path):
            raise RuntimeError("地图文件不完整")

        pgm = (path / "map.pgm").read_bytes()

        # 读取Nav2保存的P5二进制PGM图像。
        header = re.match(
            rb"P5\s+(?:#[^\r\n]*[\r\n]+\s*)*"
            rb"(\d+)\s+(\d+)\s+"
            rb"(?:#[^\r\n]*[\r\n]+\s*)*"
            rb"(\d+)(?:\r\n|[ \t\r\n])",
            pgm
        )

        if header is None:
            raise RuntimeError("Unsupported PGM format")

        w, h, maximum = map(int, header.groups())

        pixels = pgm[header.end():]

        if (
            maximum != 255
            or w <= 0
            or h <= 0
            or w * h > MAX_MAP_CELLS
            or len(pixels) != w * h
        ):
            raise RuntimeError("Invalid map image")

        meta = yaml.safe_load(
            (path / "map.yaml").read_text()
        )

        with self.data_lock:

            self.map_data = {
                "kind": "preview",
                "width": w,
                "height": h,
                "resolution": float(meta["resolution"]),
                "origin": meta["origin"],
                "frame_id": "map",
                "gray": base64.b64encode(
                    pixels
                ).decode("ascii")
            }

            self.map_at = None
            self.pose = None
            self.pose_at = None
            self.selected_map = name

    def status(self):
        """
        @description : 返回SLAM运行状态及历史地图
        """

        running = self.running()

        with self.data_lock:

            phase = self.phase

            if not running and phase == "mapping":

                phase = "error"

            age = (
                time.monotonic() - self.map_at
                if self.map_at is not None
                else None
            )

            return {
                "success": True,
                "phase": phase,
                "running": running,
                "manual_active": self.manual_active(),
                "manual_ready": self.manual_ready(),
                "manual_revision": self.manual_revision,
                "manual_reason": self.manual_reason,
                "selected_map": self.selected_map,
                "last_error": self.last_error,
                "map_ready": self.map_data is not None,
                "map_age_s": age,
                "map_kind": (
                    self.map_data["kind"]
                    if self.map_data else None
                ),
                "maps": self.list_maps()
            }

    def navigation_snapshot(self):
        """
        @description : 提供导航运动控制所需轻量级快照
        """

        with self.data_lock:

            age = (
                max(0.0, time.monotonic() - self.pose_at)
                if self.pose_at is not None
                else None
            )

            return {
                "success": True,
                "manual_ready": self.manual_ready(),
                "revision": self.manual_revision,
                "pose": (
                    self.pose["value"]
                    if self.pose else None
                ),
                "pose_age_s": age,
                "plan": self.get_navigation_plan(),
                "sample_ns": time.time_ns()
            }

    def get_map(self):
        """
        @description : 返回地图图像和最近机器人位姿
        """

        with self.data_lock:

            if self.map_data is None:

                return {
                    "success": True,
                    "map": None
                }

            data = dict(self.map_data)

            data["manual_revision"] = self.manual_revision

            data["nav_plan"] = self.get_navigation_plan()

            data["pose"] = None
            data["pose_stale"] = False
            data["pose_age_s"] = None

            if (
                (self.running() or self.manual_active())
                and self.pose is not None
                and self.pose_at is not None
                and self.pose["frame_id"] == data["frame_id"]
                and data["kind"] in ("live", "manual")
            ):

                data["pose"] = self.pose["value"]

                age_s = max(
                    0.0,
                    time.monotonic() - self.pose_at
                )

                data["pose_age_s"] = round(age_s, 3)

                data["pose_stale"] = (
                    not self.manual_ready()
                    if self.manual_active()
                    else age_s > 2.0
                )

            return {
                "success": True,
                "map": data
            }

    def action(self, payload):
        """
        @description : 串行处理SLAM管理命令
        @param payload : 操作请求
        """

        if not self.action_lock.acquire(blocking=False):

            return {
                "success": False,
                "message": "已有SLAM操作正在执行"
            }

        try:

            action = payload.get("action")

            self.last_error = None

            if self.manual_active() and action in (
                "start", "stop", "preview", "load", "save"
            ):

                raise RuntimeError("请先退出历史地图定位模式")

            if action in (
                "manual_open",
                "manual_close",
                "manual_pose",
                "start",
                "stop",
                "preview",
                "load"
            ):

                self.clear_navigation_plan()

            if action == "nav_plan":

                self.create_navigation_plan(payload)

            elif action == "nav_clear":

                self.clear_navigation_plan()

            elif action == "manual_open":

                self.open_manual_map(payload.get("name"))

            elif action == "manual_close":

                self.close_manual_map()

            elif action == "manual_pose":

                self.set_manual_pose(payload)

            elif action == "start":

                self.start_mapping()

            elif action == "stop":

                self.stop_mapping()

            elif action == "save":

                self.save_map(payload.get("name"))

            elif action == "preview":

                self.preview_map(payload.get("name"))

            elif action == "load":

                if payload.get("confirm_origin") is not True:
                    raise RuntimeError("请确认机器人已回到建图起点")

                self.start_mapping(payload.get("name"))

            else:

                raise ValueError("Unknown action")

            return self.status()

        except Exception as error:

            self.last_error = str(error)

            return {
                "success": False,
                "message": str(error)
            }

        finally:

            self.action_lock.release()


def main():
    """
    @description : 启动ROS2管理节点和内部HTTP接口
    """

    rclpy.init(
        signal_handler_options=SignalHandlerOptions.NO
    )

    node = SlamManager()

    class Handler(BaseHTTPRequestHandler):

        def reply(self, data):
            """
            @description : 返回JSON响应
            """

            content = json.dumps(
                data,
                ensure_ascii=False,
                allow_nan=False
            ).encode()

            self.send_response(200)

            self.send_header(
                "Content-Type",
                "application/json; charset=utf-8"
            )

            self.send_header(
                "Content-Length",
                str(len(content))
            )

            self.end_headers()

            try:
                self.wfile.write(content)
            except (BrokenPipeError, ConnectionResetError):
                pass

        def do_GET(self):

            if self.path == "/status":

                self.reply(node.status())

            elif self.path == "/nav/state":

                self.reply(
                    node.navigation_snapshot()
                )

            elif self.path == "/map":

                self.reply(node.get_map())

            else:

                self.send_error(404)

        def do_POST(self):

            if self.path != "/action":

                self.send_error(404)
                return

            try:

                length = int(
                    self.headers.get("Content-Length", "0")
                )

                if not 0 < length <= 4096:
                    raise ValueError("Invalid body length")

                payload = json.loads(
                    self.rfile.read(length)
                )

                if not isinstance(payload, dict):
                    raise ValueError("Invalid payload")

                self.reply(node.action(payload))

            except Exception as error:

                self.reply({
                    "success": False,
                    "message": str(error)
                })

        def log_message(self, *_):
            pass

    server = ThreadingHTTPServer(
        ("0.0.0.0", HTTP_PORT),
        Handler
    )

    server.daemon_threads = True

    threading.Thread(
        target=server.serve_forever,
        daemon=True
    ).start()

    def shutdown_handler(*_):
        SHUTDOWN.set()

    signal.signal(signal.SIGINT, shutdown_handler)
    signal.signal(signal.SIGTERM, shutdown_handler)

    print("SLAM Manager HTTP ready", flush=True)

    try:

        while rclpy.ok() and not SHUTDOWN.is_set():

            rclpy.spin_once(
                node,
                timeout_sec=0.1
            )

    finally:

        server.shutdown()
        server.server_close()

        node.close_manual_map()

        node.stop_mapping()

        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()

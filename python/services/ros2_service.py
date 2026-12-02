"""
@description : UNO Q ROS 2 业务适配服务
             : 将底盘统一遥测快照发布到 ROS 2
"""

import json
import math
import logging
import time
import uuid

from ros2_bridge import Ros2Bridge


logger = logging.getLogger(__name__)


# =====================================================
# 1. ROS 2 内部协议配置
# =====================================================

SCHEMA_VERSION = 1

CHASSIS_TOPIC = "/_uno_q/chassis_snapshot"

CHASSIS_MESSAGE_TYPE = "std_msgs/msg/String"

MESSAGE_TTL_S = 0.3

# 独立雷达内部话题。
LIDAR_TOPIC = "/_uno_q/lidar_snapshot"

LIDAR_MESSAGE_TYPE = "std_msgs/msg/String"

LIDAR_MESSAGE_TTL_S = 0.2

# ROS 2 标准底盘速度指令
CMD_VEL_TOPIC = "/cmd_vel"

CMD_VEL_MESSAGE_TYPE = "geometry_msgs/msg/Twist"

CMD_VEL_TIMEOUT_S = 0.3


# =====================================================
# 2. ROS 2 业务适配服务
# =====================================================

class ROS2Service:

    def __init__(self):

        self._bridge = Ros2Bridge()

        self._session_id = uuid.uuid4().hex

        self._sequence = 0

        self._last_error_at = -10.0

        # 注册底盘统一遥测话题

        self._bridge.advertise(
            CHASSIS_TOPIC,
            CHASSIS_MESSAGE_TYPE
        )

        # 注册独立雷达扫描帧发布器。

        self._bridge.advertise(
            LIDAR_TOPIC,
            LIDAR_MESSAGE_TYPE
        )

        # 注册 ROS 2 标准底盘速度订阅器

        self._bridge.subscribe(
            CMD_VEL_TOPIC,
            CMD_VEL_MESSAGE_TYPE
        )

    def start(self):
        """
        @description : 启动 ROS 2 通信服务
        """

        self._bridge.start()

    def stop(self):
        """
        @description : 停止 ROS 2 通信服务
        @return : true 表示正常停止
        """

        return self._bridge.stop()

    def get_cmd_vel(self):
        """
        @description : 获取最新有效 ROS 2 底盘速度指令
        @return : 速度指令字典或 None

        当前仅用于接收及验证，不直接控制 MCU。
        """

        snapshot = self._bridge.get_latest(
            CMD_VEL_TOPIC,
            max_age_s=CMD_VEL_TIMEOUT_S
        )

        if snapshot is None:
            return None

        try:

            message = snapshot["message"]

            linear = message["linear"]

            angular = message["angular"]

            values = (
                linear["x"],
                linear["y"],
                linear["z"],
                angular["x"],
                angular["y"],
                angular["z"]
            )

            # 拒绝非法数值及非有限浮点数

            if not all(
                type(value) in (int, float)
                and math.isfinite(value)
                for value in values
            ):
                return None

            # 双轮差速底盘仅支持 linear.x 和 angular.z

            unsupported = (
                linear["y"],
                linear["z"],
                angular["x"],
                angular["y"]
            )

            if any(abs(value) > 1e-6 for value in unsupported):
                return None

            linear_mmps = float(linear["x"]) * 1000.0

            angular_radps = float(angular["z"])

            if not math.isfinite(linear_mmps):
                return None

            return {
                "linear_mps": float(linear["x"]),
                "linear_mmps": linear_mmps,
                "angular_radps": angular_radps,
                "sequence": snapshot["sequence"],
                "generation": snapshot["generation"],
                "received_at": snapshot["received_at"],
                "age_ms": snapshot["age_ms"]
            }

        except (KeyError, TypeError, ValueError, OverflowError):

            return None


    def get_status(self):
        """
        @description : 获取 ROS 2 通信状态
        @return : 服务状态字典
        """

        return {
            **self._bridge.get_status(),
            "session_id": self._session_id,
            "sequence": self._sequence,
            "cmd_vel_topic": CMD_VEL_TOPIC,
            "cmd_vel_timeout_ms": int(
                CMD_VEL_TIMEOUT_S * 1000
            ),
            "cmd_vel": self.get_cmd_vel()
        }

    def publish_lidar_snapshot(self, snapshot):
        """
        @description : 提交雷达内部扫描帧
        @param snapshot : 已通过校验的雷达数据
        @return         : true 表示消息进入发送缓存
        """

        if not self._bridge.is_connected():
            return False

        payload = json.dumps(
            snapshot,
            allow_nan=False,
            separators=(",", ":")
        )

        return self._bridge.publish(
            LIDAR_TOPIC,
            LIDAR_MESSAGE_TYPE,
            {"data": payload},
            ttl_s=LIDAR_MESSAGE_TTL_S
        )


    def publish_telemetry(self, telemetry, stamp_ns):
        """
        @description : 发布统一底盘遥测快照
        @param telemetry : 完整底盘遥测数据
        @param stamp_ns : 快照系统时间，单位 ns
        @return : true 表示消息进入发送缓存
        """

        if not self._bridge.is_connected():
            return False

        try:

            chassis = telemetry["chassis"]

            self._sequence += 1

            snapshot = {
                "schema_version": SCHEMA_VERSION,

                "session_id": self._session_id,

                "sequence": self._sequence,

                "stamp_ns": stamp_ns,

                "driver_enabled": telemetry.get(
                    "driver_enabled"
                ),

                "driver_fault": telemetry.get(
                    "driver_fault"
                ),

                "control_mode": chassis.get(
                    "control_mode"
                ),

                "odom": chassis.get(
                    "odom"
                ),

                "fused_odom": chassis.get(
                    "fused_odom"
                ),

                "imu": chassis.get(
                    "imu"
                )
            }

            payload = json.dumps(
                snapshot,
                allow_nan=False,
                separators=(",", ":")
            )

            return self._bridge.publish(
                CHASSIS_TOPIC,
                CHASSIS_MESSAGE_TYPE,
                {"data": payload},
                ttl_s=MESSAGE_TTL_S
            )

        except Exception as error:

            now = time.monotonic()

            if now - self._last_error_at >= 5.0:

                logger.warning(
                    "ROS 2 telemetry publish failed: %s",
                    error
                )

                self._last_error_at = now

            return False
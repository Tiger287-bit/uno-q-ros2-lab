"""
@description : UNO Q ROS 2 业务适配服务
             : 将底盘统一遥测快照发布到 ROS 2
"""

import json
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

    def get_status(self):
        """
        @description : 获取 ROS 2 通信状态
        @return : 服务状态字典
        """

        return {
            **self._bridge.get_status(),
            "session_id": self._session_id,
            "sequence": self._sequence
        }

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
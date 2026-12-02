"""
@description : UNO Q ROS2雷达节点
             : 订阅内部扫描帧并发布标准LaserScan
"""

import json

import rclpy

from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from std_msgs.msg import String
from sensor_msgs.msg import LaserScan

from uno_q_base.laser_scan import create_laser_scan


class LidarNode(Node):

    def __init__(self):
        """
        @description : 初始化雷达订阅器与标准发布器
        """

        super().__init__("uno_q_lidar_node")

        self.declare_parameter(
            "snapshot_topic",
            "/_uno_q/lidar_snapshot"
        )

        self.declare_parameter(
            "scan_topic",
            "/scan"
        )

        self.declare_parameter(
            "frame_id",
            "laser_link"
        )

        self.declare_parameter(
            "clockwise",
            True
        )

        self.declare_parameter(
            "angle_offset_deg",
            0
        )

        self._session_id = None

        self._last_sequence = None

        self._last_stamp_ns = None

        self._received = 0

        self._published = 0

        self._rejected = 0

        self._publisher = self.create_publisher(
            LaserScan,
            self.get_parameter("scan_topic").value,
            qos_profile_sensor_data
        )

        self._subscription = self.create_subscription(
            String,
            self.get_parameter("snapshot_topic").value,
            self.handle_snapshot,
            qos_profile_sensor_data
        )

        self._timer = self.create_timer(
            5.0,
            self.report_statistics
        )

        self.get_logger().info(
            "UNO Q LiDAR node started."
        )

    def handle_snapshot(self, message):
        """
        @description : 校验扫描帧连续性并发布LaserScan
        @param message : 内部雷达String消息
        """

        self._received += 1

        try:

            data = json.loads(message.data)

            if not isinstance(data, dict):
                raise ValueError("Invalid snapshot")

            session = data.get("session_id")

            sequence = data.get("sequence")

            stamp_ns = data.get("stamp_ns")

            if (
                not isinstance(session, str)
                or not session
                or type(sequence) is not int
                or sequence <= 0
                or type(stamp_ns) is not int
            ):
                raise ValueError("Invalid frame metadata")

            # 丢弃重复帧及同一会话中的逆序帧。
            if (
                self._session_id == session
                and self._last_sequence is not None
                and sequence <= self._last_sequence
            ):
                raise ValueError("Duplicate or old frame")

            if (
                self._last_stamp_ns is not None
                and stamp_ns <= self._last_stamp_ns
            ):
                raise ValueError("Non-monotonic timestamp")

            # 本阶段采用系统时钟，检查传输新鲜度。
            now_ns = self.get_clock().now().nanoseconds

            age_s = (now_ns - stamp_ns) / 1e9

            if not -0.05 <= age_s <= 0.6:
                raise ValueError("Stale scan timestamp")

            scan = create_laser_scan(
                data,
                frame_id=self.get_parameter(
                    "frame_id"
                ).value,
                clockwise=self.get_parameter(
                    "clockwise"
                ).value,
                angle_offset_deg=self.get_parameter(
                    "angle_offset_deg"
                ).value
            )

            self._publisher.publish(scan)

            self._session_id = session

            self._last_sequence = sequence

            self._last_stamp_ns = stamp_ns

            self._published += 1

        except Exception as error:

            self._rejected += 1

            self.get_logger().warning(
                f"LiDAR frame rejected: {error}",
                throttle_duration_sec=5.0
            )

    def report_statistics(self):
        """
        @description : 定期输出雷达节点统计信息
        """

        self.get_logger().info(
            f"LiDAR received={self._received}, "
            f"published={self._published}, "
            f"rejected={self._rejected}"
        )


def main(args=None):
    """
    @description : ROS2雷达节点入口
    @param args  : ROS2启动参数
    """

    rclpy.init(args=args)

    node = LidarNode()

    try:

        rclpy.spin(node)

    except KeyboardInterrupt:

        pass

    finally:

        node.destroy_node()

        if rclpy.ok():

            rclpy.shutdown()


if __name__ == "__main__":
    main()

"""
@description : UNO Q ROS 2 标准底盘节点
             : 里程计发布、动态 TF 及底盘诊断
"""

import json
import math
import time

import rclpy

from rclpy.node import Node
from rclpy.time import Time

from rclpy.qos import (
    QoSProfile,
    ReliabilityPolicy,
    DurabilityPolicy
)

from std_msgs.msg import String
from nav_msgs.msg import Odometry
from sensor_msgs.msg import JointState, Imu

from diagnostic_msgs.msg import (
    DiagnosticArray,
    DiagnosticStatus
)

from tf2_ros import TransformBroadcaster

from uno_q_base.imu import create_imu_message

from uno_q_base.joint_states import (
    create_wheel_joint_state
)

from uno_q_base.odometry import (
    valid_odometry,
    create_odometry,
    create_transform
)

from uno_q_base.diagnostics import (
    create_diagnostics
)


# =====================================================
# 1. ROS 2 底盘节点
# =====================================================

class BaseNode(Node):

    def __init__(self):

        super().__init__("uno_q_base_node")

        # ---------------------------------------------
        # 1.1 参数声明
        # ---------------------------------------------

        defaults = {
            "snapshot_topic": "/_uno_q/chassis_snapshot",
            "odom_topic": "/odom",
            "wheel_odom_topic": "/odom/wheel",
            "diagnostics_topic": "/diagnostics",
            "odom_frame": "odom",
            "base_frame": "base_footprint",
            "joint_state_topic": "/joint_states",
            "imu_topic": "/imu/data_raw",
            "imu_frame": "imu_link",
            "wheel_radius_m": 0.0325,
            "publish_tf": True,
            "snapshot_timeout": 0.5,
            "diagnostics_rate": 1.0
        }

        for name, value in defaults.items():

            self.declare_parameter(name, value)

        self.snapshot_topic = self.param(
            "snapshot_topic"
        )

        self.odom_frame = self.param(
            "odom_frame"
        )

        self.base_frame = self.param(
            "base_frame"
        )

        self.wheel_radius_m = float(
            self.param("wheel_radius_m")
        )

        if (
            not math.isfinite(self.wheel_radius_m)
            or self.wheel_radius_m <= 0
        ):

            raise ValueError("Invalid wheel radius.")

        self.snapshot_timeout = float(
            self.param("snapshot_timeout")
        )

        diagnostics_rate = float(
            self.param("diagnostics_rate")
        )

        if not (
            math.isfinite(self.snapshot_timeout)
            and self.snapshot_timeout > 0
            and math.isfinite(diagnostics_rate)
            and diagnostics_rate > 0
        ):

            raise ValueError("Invalid base parameters.")

        # ---------------------------------------------
        # 1.2 发布器
        # ---------------------------------------------

        self.odom_pub = self.create_publisher(
            Odometry,
            self.param("odom_topic"),
            10
        )

        self.wheel_pub = self.create_publisher(
            Odometry,
            self.param("wheel_odom_topic"),
            10
        )

        self.joint_state_pub = self.create_publisher(

            JointState,

            self.param("joint_state_topic"),

            10

        )

        self.imu_frame = self.param("imu_frame")

        self.imu_pub = self.create_publisher(
            Imu,
            self.param("imu_topic"),
            10
        )

        self.last_imu_sample_count = None
        self.last_imu_stamp_ns = None

        self.diagnostics_pub = self.create_publisher(
            DiagnosticArray,
            self.param("diagnostics_topic"),
            10
        )

        self.tf_broadcaster = (
            TransformBroadcaster(self)
            if self.param("publish_tf")
            else None
        )

        # ---------------------------------------------
        # 1.3 数据连续性状态
        # ---------------------------------------------

        self.session_id = None

        self.origin_id = None

        self.last_sequence = None

        self.last_stamp_ns = None

        self.last_valid_at = None

        self.continuity_fault = None

        self.last_error = None

        self.last_error_at = -10.0

        self.latest_status = {}

        self.received_count = 0

        self.published_count = 0

        self.rejected_count = 0

        # ---------------------------------------------
        # 1.4 内部遥测订阅器
        # ---------------------------------------------

        snapshot_qos = QoSProfile(
            depth=1,

            reliability=ReliabilityPolicy.BEST_EFFORT,

            durability=DurabilityPolicy.VOLATILE
        )

        self.snapshot_sub = self.create_subscription(
            String,
            self.snapshot_topic,
            self.handle_snapshot,
            snapshot_qos
        )

        # ---------------------------------------------
        # 1.5 诊断定时器
        # ---------------------------------------------

        self.diagnostics_timer = self.create_timer(
            1.0 / diagnostics_rate,
            self.publish_diagnostics
        )

        self.get_logger().info(
            "UNO Q Base Node started."
        )

        self.get_logger().info(
            f"Snapshot topic: {self.snapshot_topic}"
        )

    def param(self, name):
        """
        @description : 获取 ROS 2 参数
        """

        return self.get_parameter(name).value

    # =================================================
    # 2. 异常数据处理
    # =================================================

    def reject(self, reason):
        """
        @description : 拒绝无效遥测并记录原因
        @param reason : 异常说明
        """

        self.rejected_count += 1

        now = time.monotonic()

        if (
            reason != self.last_error
            or now - self.last_error_at >= 5.0
        ):

            self.get_logger().warning(reason)

            self.last_error_at = now

        self.last_error = reason

    # =================================================
    # 3. 数据连续性检查
    # =================================================

    def check_continuity(
        self,
        session_id,
        origin_id,
        sequence,
        stamp_ns
    ):
        """
        @description : 检查会话、原点及数据顺序
        @return : true 表示允许发布
        """

        if self.continuity_fault is not None:
            return False

        if self.session_id is None:

            self.session_id = session_id

            self.origin_id = origin_id

        if session_id != self.session_id:

            self.continuity_fault = (
                "App session changed. Restart base node."
            )

        elif origin_id != self.origin_id:

            self.continuity_fault = (
                "Odometry origin changed. "
                "Restart localization and base node."
            )

        elif (
            self.last_sequence is not None
            and sequence < self.last_sequence
        ):

            self.continuity_fault = (
                "Snapshot sequence moved backwards."
            )

        if self.continuity_fault is not None:

            self.reject(self.continuity_fault)

            return False

        # 忽略完全重复的序号

        if sequence == self.last_sequence:
            return False

        if (
            self.last_stamp_ns is not None
            and stamp_ns <= self.last_stamp_ns
        ):

            self.reject(
                "Snapshot timestamp is not increasing."
            )

            return False

        return True

    # =================================================
    # 4. 接收并转换底盘遥测
    # =================================================

    def handle_snapshot(self, msg):
        """
        @description : 处理 App Python 底盘遥测
        @param msg : JSON String 消息
        """

        self.received_count += 1

        if self.continuity_fault is not None:
            return

        try:

            data = json.loads(msg.data)

            if not isinstance(data, dict):

                raise ValueError("Invalid snapshot.")

            if data.get("schema_version") != 1:

                raise ValueError(
                    "Unsupported schema version."
                )

            session_id = data.get("session_id")

            sequence = data.get("sequence")

            stamp_ns = data.get("stamp_ns")

            if (
                not isinstance(session_id, str)
                or not session_id
                or type(sequence) is not int
                or sequence <= 0
                or type(stamp_ns) is not int
                or stamp_ns <= 0
            ):

                raise ValueError(
                    "Invalid snapshot metadata."
                )

            # -----------------------------------------
            # 4.1 检查快照时间
            # -----------------------------------------

            age_s = (
                time.time_ns() - stamp_ns
            ) / 1e9

            if age_s > self.snapshot_timeout:

                raise ValueError(
                    "Snapshot is too old."
                )

            if age_s < -0.05:

                raise ValueError(
                    "Snapshot timestamp is in the future."
                )

            # -----------------------------------------
            # 4.2 检查里程计
            # -----------------------------------------

            wheel = data.get("odom")

            fused = data.get("fused_odom")

            if not (
                valid_odometry(wheel)
                and valid_odometry(fused)
            ):

                raise ValueError(
                    "Wheel or fused odometry invalid."
                )

            origin_id = fused.get("origin_id")

            if (
                type(origin_id) is not int
                or origin_id < 0
                or wheel.get("origin_id") != origin_id
            ):

                raise ValueError(
                    "Odometry origin mismatch."
                )

            # -----------------------------------------
            # 4.3 检查会话连续性
            # -----------------------------------------

            if not self.check_continuity(
                session_id,
                origin_id,
                sequence,
                stamp_ns
            ):

                return

            # -----------------------------------------
            # 4.4 创建标准 ROS 2 消息
            # -----------------------------------------

            stamp = Time(
                nanoseconds=stamp_ns
            ).to_msg()

            wheel_msg = create_odometry(
                wheel,
                stamp,
                self.odom_frame,
                self.base_frame
            )

            fused_msg = create_odometry(
                fused,
                stamp,
                self.odom_frame,
                self.base_frame
            )

            # -----------------------------------------
            # 4.5 发布里程计与动态 TF
            # -----------------------------------------

            self.wheel_pub.publish(wheel_msg)

            self.odom_pub.publish(fused_msg)

            imu_data = data.get("imu")

            imu_msg = create_imu_message(
                imu_data,
                stamp_ns,
                self.imu_frame
            )

            if imu_msg is not None:

                count = imu_data["sample_count"]

                imu_stamp_ns = (
                    imu_msg.header.stamp.sec * 1000000000
                    + imu_msg.header.stamp.nanosec
                )

                if (
                    count != self.last_imu_sample_count
                    and (
                        self.last_imu_stamp_ns is None
                        or imu_stamp_ns > self.last_imu_stamp_ns
                    )
                ):

                    self.imu_pub.publish(imu_msg)

                    self.last_imu_sample_count = count
                    self.last_imu_stamp_ns = imu_stamp_ns

            joint_state = create_wheel_joint_state(

                wheel,

                stamp,

                self.wheel_radius_m

            )

            if joint_state is not None:

                self.joint_state_pub.publish(
                    joint_state
                )

            if self.tf_broadcaster is not None:

                transform = create_transform(
                    fused_msg
                )

                self.tf_broadcaster.sendTransform(
                    transform
                )

            # -----------------------------------------
            # 4.6 更新诊断状态
            # -----------------------------------------

            first_sample = self.last_valid_at is None

            self.last_sequence = sequence

            self.last_stamp_ns = stamp_ns

            self.last_valid_at = time.monotonic()

            self.published_count += 1

            self.last_error = None

            imu = data.get("imu") or {}

            self.latest_status = {
                "origin_id": origin_id,

                "fusion_mode": fused.get("mode"),

                "imu_valid": imu.get("valid"),

                "stationary": fused.get("stationary"),

                "driver_enabled": data.get(
                    "driver_enabled"
                ),

                "driver_fault": data.get(
                    "driver_fault"
                ),

                "control_mode": data.get(
                    "control_mode"
                ),

                "snapshot_age_ms": round(
                    age_s * 1000.0, 3
                )
            }

            if first_sample:

                self.get_logger().info(
                    "First valid chassis snapshot received."
                )

        except Exception as error:

            self.reject(
                f"Snapshot rejected: {error}"
            )

    # =================================================
    # 5. 发布底盘诊断
    # =================================================

    def publish_diagnostics(self):
        """
        @description : 发布 ROS 2 标准诊断信息
        """

        age_s = (
            time.monotonic() - self.last_valid_at
            if self.last_valid_at is not None
            else None
        )

        level = DiagnosticStatus.OK

        message = "Chassis telemetry ready."

        if self.continuity_fault is not None:

            level = DiagnosticStatus.ERROR

            message = self.continuity_fault

        elif (
            age_s is None
            or age_s > self.snapshot_timeout
        ):

            level = DiagnosticStatus.STALE

            message = "Chassis telemetry unavailable."

        elif self.last_error is not None:

            level = DiagnosticStatus.ERROR

            message = self.last_error

        elif self.latest_status.get("driver_fault"):

            level = DiagnosticStatus.ERROR

            message = "Motor driver fault."

        elif (
            self.latest_status.get("imu_valid") is not True
            or self.latest_status.get("fusion_mode") in (
                "wheel_only",
                "imu_rejected"
            )
        ):

            level = DiagnosticStatus.WARN

            message = "Odometry fusion degraded."

        values = {
            **self.latest_status,

            "session_id": self.session_id,

            "sequence": self.last_sequence,

            "received_count": self.received_count,

            "published_count": self.published_count,

            "rejected_count": self.rejected_count,

            "last_error": self.last_error,

            "last_valid_age_ms": (
                round(age_s * 1000.0, 3)
                if age_s is not None
                else None
            )
        }

        diagnostics = create_diagnostics(
            self.get_clock().now().to_msg(),
            level,
            message,
            values
        )

        self.diagnostics_pub.publish(
            diagnostics
        )


# =====================================================
# 6. 节点入口
# =====================================================

def main(args=None):

    rclpy.init(args=args)

    node = None

    try:

        node = BaseNode()

        rclpy.spin(node)

    except KeyboardInterrupt:

        pass

    finally:

        if node is not None:

            node.destroy_node()

        if rclpy.ok():

            rclpy.shutdown()


if __name__ == "__main__":

    main()
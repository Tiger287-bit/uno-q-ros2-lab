"""
@description : UNO Q Robot手柄安全控制节点
             : 提供比例速度转换、定时发布及输入超时保护
"""

import math
import time

import rclpy

from rclpy.node import Node
from rclpy.clock import Clock, ClockType

from rclpy.qos import (
    QoSProfile,
    ReliabilityPolicy,
    DurabilityPolicy
)

from sensor_msgs.msg import Joy
from geometry_msgs.msg import Twist


# =====================================================
# 1. 手柄控制参数
# =====================================================

ENABLE_BUTTON = 7

LINEAR_AXIS = 1
ANGULAR_AXIS = 2

# 最大线速度，单位m/s。
MAX_LINEAR = 0.15

# 最大角速度，单位rad/s。
MAX_ANGULAR = 0.8

# 回中判断阈值。
NEUTRAL_THRESHOLD = 0.02

# 首次回中确认时间，单位s。
STARTUP_NEUTRAL_TIME = 0.50

# 待机故障后停止心跳的最短时间，单位s。
# 必须超过底盘通信超时，避免保留旧运动授权。
IDLE_RECOVERY_TIME = 1.0

# 手柄数据有效期，单位s。
JOY_TIMEOUT = 0.20

# 速度指令发布频率，单位Hz。
PUBLISH_HZ = 20.0


# =====================================================
# 2. 手柄安全控制节点
# =====================================================

class JoySafetyNode(Node):

    def __init__(self):
        """
        @description : 初始化手柄控制状态及ROS2通信接口
        """

        super().__init__("uno_q_joy_safety")

        self.state = "WAIT_NEUTRAL"

        self.neutral_confirmed = False

        # 启动阶段连续回中的起始时间。
        self.neutral_since = None

        # 待机故障恢复截止时间。
        self.recovery_not_before = 0.0

        # 限制启动阶段诊断日志输出频率。
        self.startup_log_at = float("-inf")
        self.startup_warn_at = float("-inf")

        self.last_joy_at = None
        self.last_stamp_ns = None

        # 手柄输入通信诊断。
        self.joy_rx_count = 0

        self.joy_valid_count = 0

        self.joy_duplicate_count = 0

        self.joy_max_gap_ms = 0.0

        self.linear = 0.0
        self.angular = 0.0

        # 只保留最新手柄消息，避免旧指令积压。
        joy_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE
        )

        # 与现有rosbridge订阅接口兼容。
        cmd_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE
        )

        self.publisher = self.create_publisher(
            Twist,
            "cmd_vel",
            cmd_qos
        )

        self.subscription = self.create_subscription(
            Joy,
            "/joy",
            self.on_joy,
            joy_qos
        )

        # 使用单调时钟驱动定时器。
        self.steady_clock = Clock(
            clock_type=ClockType.STEADY_TIME
        )

        self.timer = self.create_timer(
            1.0 / PUBLISH_HZ,
            self.on_timer,
            clock=self.steady_clock
        )

        self.get_logger().info(
            "Joy safety node started. "
            "Release enable button and center sticks."
        )

        self.get_logger().info(
            f"Output topic: {self.publisher.topic_name}"
        )

    def set_state(self, state):
        """
        @description : 更新手柄安全控制状态
        @param state : 新状态名称
        """

        if self.state != state:

            self.get_logger().info(
                f"{self.state} -> {state}"
            )

            self.state = state

    def publish_velocity(self, linear=0.0, angular=0.0):
        """
        @description   : 发布差速底盘速度指令
        @param linear  : 线速度，单位m/s
        @param angular : 角速度，单位rad/s
        """

        msg = Twist()

        msg.linear.x = float(linear)

        msg.angular.z = float(angular)

        self.publisher.publish(msg)

    def fail(self, reason):
        """
        @description : 锁定手柄控制并停止持续发送心跳
        @param reason : 故障原因
        """

        if self.state == "FAULT":
            return

        # 启动或静止待机时发生输入异常，
        # 停止心跳并重新进行回中确认。
        startup_errors = (
            "Joy input gap exceeded",
            "Joy input timeout",
            "Joy source timestamp expired",
            "Invalid or stale Joy timestamp",
            "Joy timestamp moved backwards",
            "Invalid Joy message size",
            "Invalid joystick input"
        )

        if (
            self.state in ("WAIT_NEUTRAL", "READY")
            and self.linear == 0.0
            and self.angular == 0.0
            and reason in startup_errors
        ):

            now = time.monotonic()

            self.linear = 0.0
            self.angular = 0.0

            # 清除旧输入及之前的回中确认。
            self.neutral_confirmed = False

            self.neutral_since = None
            self.last_joy_at = None
            self.last_stamp_ns = None

            # 停止发送速度心跳，等待旧授权超时。
            self.recovery_not_before = (
                now + IDLE_RECOVERY_TIME
            )

            self.set_state("WAIT_NEUTRAL")

            if now - self.startup_warn_at >= 1.0:

                self.startup_warn_at = now

                self.get_logger().warning(
                    f"Idle input recovery: {reason}. "
                    "Waiting for stable neutral input."
                )

            return

        # ACTIVE状态或其他安全故障，
        # 继续执行原有故障锁定机制。
        self.linear = 0.0
        self.angular = 0.0

        self.neutral_confirmed = False

        self.set_state("FAULT")

        # 仅发送一次停止指令。
        self.publish_velocity()

        input_age_ms = (
            (time.monotonic() - self.last_joy_at)
            * 1000.0
            if self.last_joy_at is not None
            else -1.0
        )

        self.get_logger().error(
            f"{reason}; "
            f"input_age_ms={input_age_ms:.2f}; "
            f"rx_count={self.joy_rx_count}; "
            f"valid_count={self.joy_valid_count}; "
            f"duplicate_count={self.joy_duplicate_count}; "
            f"max_gap_ms={self.joy_max_gap_ms:.2f}. "
            "Disarm robot and restart joystick launch."
        )

    def on_joy(self, msg):
        """
        @description : 校验手柄输入并更新控制状态机
        @param msg   : sensor_msgs/msg/Joy消息
        """

        if self.state == "FAULT":
            return

        now = time.monotonic()

        self.joy_rx_count += 1

        # 记录有效输入之间的时间间隔。
        if self.last_joy_at is not None:

            gap_ms = (
                now - self.last_joy_at
            ) * 1000.0

            self.joy_max_gap_ms = max(
                self.joy_max_gap_ms,
                gap_ms
            )

        # 检测相邻有效输入之间是否发生断流。
        if self.last_joy_at is not None:

            if now - self.last_joy_at > JOY_TIMEOUT:

                self.fail("Joy input gap exceeded")

                return

        # 检查输入数组长度。
        if (
            len(msg.axes) <= max(LINEAR_AXIS, ANGULAR_AXIS)
            or len(msg.buttons) <= ENABLE_BUTTON
        ):

            self.fail("Invalid Joy message size")

            return

        # 检查消息时间戳，拒绝陈旧数据。
        stamp_ns = (
            msg.header.stamp.sec * 1000000000
            + msg.header.stamp.nanosec
        )

        age_s = (
            self.get_clock().now().nanoseconds - stamp_ns
        ) / 1000000000.0

        if stamp_ns <= 0 or not -0.05 <= age_s <= JOY_TIMEOUT:

            self.fail("Invalid or stale Joy timestamp")

            return

        if self.last_stamp_ns is not None:

            if stamp_ns < self.last_stamp_ns:

                self.fail("Joy timestamp moved backwards")

                return

            # 重复时间戳不刷新输入有效期。
            if stamp_ns == self.last_stamp_ns:

                self.joy_duplicate_count += 1

                return

        linear_axis = float(msg.axes[LINEAR_AXIS])
        angular_axis = float(msg.axes[ANGULAR_AXIS])

        button = msg.buttons[ENABLE_BUTTON]

        # 检查摇杆数值及使能键状态。
        if (
            not math.isfinite(linear_axis)
            or not math.isfinite(angular_axis)
            or abs(linear_axis) > 1.0001
            or abs(angular_axis) > 1.0001
            or button not in (0, 1)
        ):

            self.fail("Invalid joystick input")

            return

        linear_axis = max(-1.0, min(1.0, linear_axis))
        angular_axis = max(-1.0, min(1.0, angular_axis))

        self.last_joy_at = now
        self.last_stamp_ns = stamp_ns

        self.joy_valid_count += 1

        neutral = (
            abs(linear_axis) <= NEUTRAL_THRESHOLD
            and abs(angular_axis) <= NEUTRAL_THRESHOLD
        )

        # 首次启动必须连续稳定回中500ms，
        # 且使能键处于释放状态。
        if not self.neutral_confirmed:

            self.linear = 0.0
            self.angular = 0.0

            if (
                button == 0
                and neutral
                and now >= self.recovery_not_before
            ):

                if self.neutral_since is None:

                    self.neutral_since = now

                elapsed = now - self.neutral_since

                if elapsed >= STARTUP_NEUTRAL_TIME:

                    self.neutral_confirmed = True

                    self.set_state("READY")

                    self.get_logger().info(
                        "Startup neutral check passed."
                    )

            else:

                self.neutral_since = None

            # 每秒输出一次启动状态，方便检查
            # 摇杆是否真正回中及使能键是否释放。
            if (
                not self.neutral_confirmed
                and now - self.startup_log_at >= 1.0
            ):

                self.startup_log_at = now

                self.get_logger().info(
                    f"WAIT_NEUTRAL: "
                    f"enable={button}, "
                    f"linear_axis={linear_axis:.3f}, "
                    f"angular_axis={angular_axis:.3f}"
                )

            return

        # 松开使能键立即停止。
        if button == 0:

            was_active = self.state == "ACTIVE"

            self.linear = 0.0
            self.angular = 0.0

            if neutral:

                self.neutral_confirmed = True

                self.set_state("READY")

            else:

                self.set_state("WAIT_NEUTRAL")

            if was_active:

                self.publish_velocity()

            return

        # 只有先松开使能键并回中，
        # 才允许进入ACTIVE状态。
        if self.state == "READY":

            if not neutral:

                self.set_state("WAIT_NEUTRAL")

                return

            self.set_state("ACTIVE")

        if self.state != "ACTIVE":

            self.linear = 0.0
            self.angular = 0.0

            return

        # 将摇杆输入转换为比例速度指令。
        self.linear = (
            0.0
            if abs(linear_axis) <= NEUTRAL_THRESHOLD
            else linear_axis * MAX_LINEAR
        )

        self.angular = (
            0.0
            if abs(angular_axis) <= NEUTRAL_THRESHOLD
            else angular_axis * MAX_ANGULAR
        )

    def on_timer(self):
        """
        @description : 以固定频率发布通过安全检查的速度指令
        """

        if self.state == "FAULT":
            return

        # 检测其他速度发布者。
        # 注意：这是冲突检测，而非完整控制源仲裁。
        if self.count_publishers(self.publisher.topic_name) > 1:

            self.fail("Multiple velocity publishers detected")

            return

        if self.last_joy_at is None:
            return

        # 手柄输入超时后锁定节点。
        if time.monotonic() - self.last_joy_at > JOY_TIMEOUT:

            self.fail("Joy input timeout")

            return

        # 再次检查原始消息的实际时间戳。
        source_age = (
            self.get_clock().now().nanoseconds
            - self.last_stamp_ns
        ) / 1000000000.0

        if not -0.05 <= source_age <= JOY_TIMEOUT:

            self.fail("Joy source timestamp expired")

            return

        # 首次回中确认之前不发送授权心跳。
        if not self.neutral_confirmed:
            return

        if self.state == "ACTIVE":

            self.publish_velocity(
                self.linear,
                self.angular
            )

        else:

            # 正常连接时持续发送零速度，
            # 使松开按键不会导致ROS2授权超时。
            self.publish_velocity()


# =====================================================
# 3. 程序入口
# =====================================================

def main():
    """
    @description : 启动手柄安全控制节点
    """

    rclpy.init()

    node = JoySafetyNode()

    try:

        rclpy.spin(node)

    except KeyboardInterrupt:

        pass

    finally:

        # 正常退出时尽可能发送停止指令。
        if rclpy.ok():

            node.publish_velocity()

        node.destroy_node()

        if rclpy.ok():

            rclpy.shutdown()


if __name__ == "__main__":

    main()

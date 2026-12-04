"""
@description : UNO Q无线手柄正式控制节点
             : 复用原有手柄安全状态机
             : 提供独立速度及实体按键授权通道
"""

import json
import time

import rclpy

from std_msgs.msg import String

from rclpy.qos import (
    QoSProfile,
    ReliabilityPolicy,
    DurabilityPolicy
)

from .joy_safety_node import JoySafetyNode


JOY_CONTROL_TOPIC = "/_uno_q/joy_control"

ARM_HOLD_TIME = 1.0


class JoyControlNode(JoySafetyNode):

    def __init__(self):
        """
        @description : 初始化正式手柄控制节点
        """

        self.press_ns = None
        self.press_at = None
        self.neutral_hold = False

        super().__init__()

        qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE
        )

        self.control_publisher = self.create_publisher(
            String,
            JOY_CONTROL_TOPIC,
            qos
        )

        self.get_logger().info(
            "Integrated joystick control enabled."
        )

    def set_state(self, state):
        """
        @description : 更新状态并记录新的使能键按下事件
        @param state : 新状态
        """

        previous = self.state

        super().set_state(state)

        if previous == state:
            return

        if previous == "READY" and state == "ACTIVE":

            self.press_ns = time.time_ns()
            self.press_at = time.monotonic()
            self.neutral_hold = True

        else:

            self.press_ns = None
            self.press_at = None
            self.neutral_hold = False

    def on_joy(self, msg):
        """
        @description : 复用原有手柄安全输入处理
        @param msg : Joy消息
        """

        super().on_joy(msg)

        if self.linear != 0.0 or self.angular != 0.0:
            self.neutral_hold = False

    def publish_velocity(self, linear=0.0, angular=0.0):
        """
        @description : 发布速度及实体授权状态
        @param linear : 线速度，单位m/s
        @param angular : 角速度，单位rad/s
        """

        super().publish_velocity(linear, angular)

        valid = (
            self.neutral_confirmed
            and self.state != "FAULT"
            and self.last_stamp_ns is not None
            and self.last_joy_at is not None
            and time.monotonic() - self.last_joy_at <= 0.2
        )

        arm_ready = (
            valid
            and self.state == "ACTIVE"
            and self.neutral_hold
            and self.press_at is not None
            and time.monotonic() - self.press_at >= ARM_HOLD_TIME
            and linear == 0.0
            and angular == 0.0
        )

        msg = String()

        msg.data = json.dumps({
            "schema_version": 1,
            "stamp_ns": time.time_ns(),
            "joy_stamp_ns": self.last_stamp_ns,
            "valid": valid,
            "state": self.state,
            "press_ns": self.press_ns,
            "arm_ready": arm_ready,
            "linear_mps": float(linear),
            "angular_radps": float(angular)
        }, allow_nan=False)

        self.control_publisher.publish(msg)

    def on_timer(self):
        """
        @description : 执行原有安全检查及速度发布
        """

        if self.count_publishers(JOY_CONTROL_TOPIC) > 1:

            self.fail(
                "Multiple joystick control publishers"
            )

            return

        super().on_timer()


def main():
    """
    @description : 启动正式无线手柄控制节点
    """

    rclpy.init()

    node = JoyControlNode()

    try:

        rclpy.spin(node)

    except KeyboardInterrupt:

        pass

    finally:

        if rclpy.ok():

            node.neutral_confirmed = False
            node.neutral_hold = False
            node.publish_velocity()

        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()

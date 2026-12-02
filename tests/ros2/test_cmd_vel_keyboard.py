"""
UNO Q ROS2 底盘交互式运动测试。

持续发布零速度，等待 WebUI 授权。
每次运动最多持续 2 秒。
"""

import sys
import time
import select

import rclpy

from geometry_msgs.msg import Twist


# =====================================================
# 1. 测试配置
# =====================================================

TOPIC = "/cmd_vel"

PUBLISH_HZ = 20.0

LINEAR_SPEED = 0.15

ANGULAR_SPEED = 0.8

MOTION_DURATION = 2.0

STOP_DURATION = 2.0


COMMANDS = {

    "w": (LINEAR_SPEED, 0.0, "前进"),

    "s": (-LINEAR_SPEED, 0.0, "后退"),

    "a": (0.0, ANGULAR_SPEED, "左转"),

    "d": (0.0, -ANGULAR_SPEED, "右转"),

    "e": (LINEAR_SPEED, ANGULAR_SPEED, "左弧线"),

    "r": (LINEAR_SPEED, -ANGULAR_SPEED, "右弧线"),

}


def print_help():

    print("""
========================================
       UNO Q ROS2 Motion Test
========================================

W : 前进
S : 后退
A : 左转
D : 右转
E : 左弧线
R : 右弧线
X : 停止
Q : 退出并停止发布

输入字母后按 Enter。

每次运动持续 2 秒。
运动结束后自动恢复零速度。
运动之间保留 2 秒停止时间。

请先在 WebUI 中授权 ROS2 控制，
并确认 fresh_zero_seen 为 true。

========================================
""", flush=True)


# =====================================================
# 2. ROS2 测试节点
# =====================================================

class MotionTest:

    def __init__(self):

        self.node = rclpy.create_node(
            "uno_q_motion_test"
        )

        self.publisher = self.node.create_publisher(
            Twist,
            TOPIC,
            1
        )

        self.linear = 0.0

        self.angular = 0.0

        self.motion_until = 0.0

        self.ready_at = 0.0

        self.running = True

    def publish(self):

        msg = Twist()

        msg.linear.x = self.linear

        msg.angular.z = self.angular

        self.publisher.publish(msg)

    def stop(self):

        self.linear = 0.0

        self.angular = 0.0

        self.motion_until = 0.0

        self.ready_at = (
            time.monotonic() + STOP_DURATION
        )

    def handle_input(self, command):

        command = command.strip().lower()

        if command == "q":

            self.stop()

            self.running = False

            return

        if command == "x":

            self.stop()

            print("已发送停止指令", flush=True)

            return

        if command not in COMMANDS:

            return

        if self.motion_until > 0:

            print(
                "当前运动尚未结束，请等待或输入 X 停止。",
                flush=True
            )

            return

        if time.monotonic() < self.ready_at:

            print(
                "正在等待车轮停止，请稍后重新输入。",
                flush=True
            )

            return

        if self.publisher.get_subscription_count() == 0:

            print(
                "没有 cmd_vel 订阅者，拒绝运动。",
                flush=True
            )

            return

        if self.node.count_publishers(TOPIC) > 1:

            print(
                "检测到其他 cmd_vel 发布者，拒绝运动。",
                flush=True
            )

            self.stop()

            return

        linear, angular, name = COMMANDS[command]

        self.linear = linear

        self.angular = angular

        self.motion_until = (
            time.monotonic() + MOTION_DURATION
        )

        print(
            f"{name}: "
            f"v={linear:.2f} m/s, "
            f"w={angular:.2f} rad/s",
            flush=True
        )

    def run(self):

        print_help()

        while self.running and rclpy.ok():

            now = time.monotonic()

            # 检测其他控制源

            if self.node.count_publishers(TOPIC) > 1:

                self.stop()

                print(
                    "检测到多个 cmd_vel 发布者，结束测试。",
                    flush=True
                )

                break

            # 运动定时结束

            if (
                self.motion_until > 0
                and now >= self.motion_until
            ):

                self.stop()

                print(
                    "运动完成，恢复零速度。",
                    flush=True
                )

            # 非阻塞读取终端输入

            readable, _, _ = select.select(
                [sys.stdin],
                [],
                [],
                0
            )

            if readable:

                command = sys.stdin.readline()

                if not command:

                    self.running = False

                    break

                self.handle_input(command)

            # 固定频率发布速度

            self.publish()

            rclpy.spin_once(
                self.node,
                timeout_sec=0
            )

            time.sleep(1.0 / PUBLISH_HZ)

    def close(self):

        self.stop()

        if rclpy.ok():

            for _ in range(10):

                self.publish()

                time.sleep(0.05)

        self.node.destroy_node()


# =====================================================
# 3. 程序入口
# =====================================================

def main():

    rclpy.init()

    test = MotionTest()

    try:

        test.run()

    except KeyboardInterrupt:

        pass

    finally:

        test.close()

        if rclpy.ok():

            rclpy.shutdown()

        print("ROS2 运动测试结束。", flush=True)


if __name__ == "__main__":

    main()


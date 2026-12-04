"""
@description : UNO Q ROS2运动控制源选择
             : 手柄与原有键盘控制相互隔离
"""

import json
import math
import time

from .ros2_service import ROS2Service


JOY_CONTROL_TOPIC = "/_uno_q/joy_control"

JOY_CONTROL_TIMEOUT = 0.3


class JoystickROS2Service(ROS2Service):

    def __init__(self):
        """
        @description : 初始化控制源及手柄订阅
        """

        super().__init__()

        self.control_source = "joystick"

        self.source_since = time.monotonic()
        self.source_since_ns = time.time_ns()

        self._bridge.subscribe(
            JOY_CONTROL_TOPIC,
            "std_msgs/msg/String"
        )

    def set_control_source(self, source):
        """
        @description : 更新允许使用的运动控制源
        @param source : joystick或keyboard
        """

        if source not in ("joystick", "keyboard"):
            raise ValueError("Invalid control source")

        self.source_since = time.monotonic()
        self.source_since_ns = time.time_ns()

        self.control_source = source

    def get_joy_control(self):
        """
        @description : 获取最新有效的手柄控制帧
        @return : 控制帧字典或None
        """

        snapshot = self._bridge.get_latest(
            JOY_CONTROL_TOPIC,
            max_age_s=JOY_CONTROL_TIMEOUT
        )

        if snapshot is None:
            return None

        try:

            if snapshot["received_at"] <= self.source_since:
                return None

            frame = json.loads(
                snapshot["message"]["data"]
            )

            if frame.get("schema_version") != 1:
                return None

            if frame.get("valid") is not True:
                return None

            stamp = frame["stamp_ns"]
            joy_stamp = frame["joy_stamp_ns"]

            if type(stamp) is not int:
                return None

            if type(joy_stamp) is not int:
                return None

            if stamp <= self.source_since_ns:
                return None

            now_ns = time.time_ns()

            if not 0 <= now_ns - stamp < 300000000:
                return None

            if not -50000000 <= now_ns - joy_stamp < 300000000:
                return None

            v = frame["linear_mps"]
            w = frame["angular_radps"]

            if not all(
                type(x) in (int, float) and math.isfinite(x)
                for x in (v, w)
            ):
                return None

            if abs(v) > 0.150001 or abs(w) > 0.800001:
                return None

            state = frame["state"]

            if state not in ("READY", "ACTIVE", "WAIT_NEUTRAL"):
                return None

            if state != "ACTIVE" and (v != 0 or w != 0):
                return None

            press = frame.get("press_ns")

            if state == "ACTIVE":

                if type(press) is not int:
                    return None

                if not 0 < press <= stamp:
                    return None

            else:

                if press is not None:
                    return None

            return {
                "linear_mps": float(v),
                "linear_mmps": float(v) * 1000.0,
                "angular_radps": float(w),
                "sequence": snapshot["sequence"],
                "generation": snapshot["generation"],
                "received_at": snapshot["received_at"],
                "age_ms": snapshot["age_ms"],
                "state": state,
                "stamp_ns": stamp,
                "press_ns": press,
                "arm_ready": frame.get("arm_ready") is True
            }

        except (
            AttributeError, KeyError, TypeError,
            ValueError, OverflowError
        ):
            return None

    def get_cmd_vel(self):
        """
        @description : 只返回当前选定控制源的速度
        """

        if self.control_source == "joystick":

            return self.get_joy_control()

        cmd = super().get_cmd_vel()

        if cmd is None:
            return None

        if cmd["received_at"] <= self.source_since:
            return None

        return cmd

    def get_status(self):
        """
        @description : 获取控制源及ROS2状态
        """

        status = super().get_status()

        status["control_source"] = self.control_source

        status["cmd_vel_topic"] = (
            JOY_CONTROL_TOPIC
            if self.control_source == "joystick"
            else "/cmd_vel"
        )

        return status

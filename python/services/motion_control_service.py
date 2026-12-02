"""
UNO Q 统一运动控制权管理服务。

负责：
1. WebUI / ROS2 控制权仲裁
2. 电机驱动器使能和关闭
3. 控制权心跳与超时保护
4. 安全故障管理
"""

import logging
import time

from threading import RLock


logger = logging.getLogger(__name__)


class MotionControlService:

    SOURCE_WEBUI = "webui"
    SOURCE_ROS2 = "ros2"

    def __init__(
        self,
        mcu_service,
        webui_timeout_s=1.5,
        ros2_timeout_s=0.3
    ):

        self._mcu = mcu_service

        self.lock = RLock()

        self._timeouts = {
            self.SOURCE_WEBUI: webui_timeout_s,
            self.SOURCE_ROS2: ros2_timeout_s
        }

        self._source = None
        self._owner = None
        self._last_seen = None

        self._fault = None
        self._last_reason = "initialized"

    def is_claimed(self):

        with self.lock:

            return (
                self._owner is not None
                or self._fault is not None
            )

    def owns(self, source, owner):

        with self.lock:

            return (
                self._owner is not None
                and self._source == source
                and self._owner == owner
            )

    def _clear_owner(self):

        self._source = None
        self._owner = None
        self._last_seen = None

    def _expired(self):

        if self._owner is None:
            return False

        return (
            time.monotonic() - self._last_seen
            >= self._timeouts[self._source]
        )

    def require(self, source, owner):

        with self.lock:

            if self._fault is not None:
                raise RuntimeError(
                    "Motion safety fault is active."
                )

            if not self.owns(source, owner):
                raise RuntimeError(
                    "Current client does not own motion control."
                )

            if self._expired():
                raise RuntimeError(
                    "Motion control lease expired."
                )

    def acquire(self, source, owner):

        with self.lock:

            if source not in self._timeouts:
                raise ValueError("Invalid motion source.")

            if not isinstance(owner, str) or not owner:
                raise ValueError("Invalid motion owner.")

            if self._fault is not None:
                raise RuntimeError(
                    "Confirm driver disable before acquiring control."
                )

            if not self._mcu.is_ready():
                raise RuntimeError("MCU is not ready.")

            if self._owner is not None:

                if self._expired():

                    self.disable_and_release(
                        "previous_owner_expired"
                    )

                elif not self.owns(source, owner):

                    raise RuntimeError(
                        "Another source owns motion control."
                    )

            try:

                result = self._mcu.enable_driver()

            except Exception:

                try:
                    self.disable_and_release("enable_failed")
                except Exception:
                    logger.exception(
                        "Safety disable after enable failure failed."
                    )

                raise

            self._source = source
            self._owner = owner
            self._last_seen = time.monotonic()

            self._last_reason = "control_acquired"

            logger.info(
                "Motion control acquired: %s",
                source
            )

            return result

    def heartbeat_webui(self, owner):

        with self.lock:

            self.require(
                self.SOURCE_WEBUI,
                owner
            )

            result = self._mcu.keepalive()

            self._last_seen = time.monotonic()

            return result

    def disable_and_release(self, reason="manual_disable"):

        with self.lock:

            self._last_reason = reason

            try:

                result = self._mcu.disable_driver()

            except Exception as error:

                self._fault = str(error)

                logger.error(
                    "Motor disable failed: %s",
                    error
                )

                raise

            else:

                self._fault = None

                return result

            finally:

                self._clear_owner()

    def apply_ros2(self, owner, read_command):
        """
        执行最新有效 ROS2 运动指令。

        MCU 心跳与速度指令分别刷新。
        禁止过期指令及重复指令持续驱动机器人。
        """

        with self.lock:

            self.require(
                self.SOURCE_ROS2,
                owner
            )

            command = read_command()

            if command is None:

                raise RuntimeError(
                    "No new ROS2 command"
                )

            # 刷新 MCU 通用运动控制心跳

            self._mcu.keepalive()

            # RPC 调用后重新读取最新速度
            # 防止执行已经过期的指令

            command = read_command()

            if command is None:

                raise RuntimeError(
                    "ROS2 command unavailable after heartbeat"
                )

            self.require(
                self.SOURCE_ROS2,
                owner
            )

            if (
                time.monotonic() - command["received_at"]
                >= self._timeouts[self.SOURCE_ROS2]
            ):

                raise RuntimeError(
                    "ROS2 command expired before dispatch"
                )

            self._mcu.set_chassis_velocity(
                command["linear_mmps"],
                command["angular_radps"],
                False
            )

            if (
                time.monotonic() - command["received_at"]
                >= self._timeouts[self.SOURCE_ROS2]
            ):

                raise RuntimeError(
                    "ROS2 command expired during RPC"
                )

            # 以消息实际接收时间作为控制权心跳时间

            self._last_seen = command["received_at"]

            return command


    def check_timeout(self):

        with self.lock:

            if self._owner is None:
                return

            if not self._mcu.is_ready():

                reason = "mcu_not_ready"

            elif self._expired():

                reason = "controller_timeout"

            else:

                return

            try:

                self.disable_and_release(reason)

            except Exception:

                logger.exception(
                    "Motion safety stop failed. "
                    "MCU watchdog remains responsible "
                    "for local protection."
                )

    def get_status(self):

        with self.lock:

            now = time.monotonic()

            if self._fault is not None:

                mode = "fault"

            elif self._source is None:

                mode = "disabled"

            else:

                mode = self._source

            age_ms = (
                (now - self._last_seen) * 1000.0
                if self._last_seen is not None
                else None
            )

            return {
                "mode": mode,
                "source": self._source,
                "control_acquired": self._owner is not None,
                "heartbeat_age_ms": age_ms,
                "webui_timeout_ms": int(
                    self._timeouts[self.SOURCE_WEBUI] * 1000
                ),
                "ros2_timeout_ms": int(
                    self._timeouts[self.SOURCE_ROS2] * 1000
                ),
                "fault": self._fault,
                "last_reason": self._last_reason
            }

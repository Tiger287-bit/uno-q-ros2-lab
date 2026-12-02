"""
UNO Q ROS2 运动控制执行器。

负责：
1. ROS2 控制权显式授权
2. cmd_vel 指令有效性检查
3. 速度限制
4. MCU 运动指令下发
5. 通信超时及故障停车
"""

import hmac
import logging
import math
import os
import secrets
import tempfile
import time

from pathlib import Path
from threading import Event, Thread


logger = logging.getLogger(__name__)


# =====================================================
# 1. 运动控制配置
# =====================================================

TOKEN_PATH = Path('/tmp/uno-q-ros2-arm.token')

OWNER = 'ros2_executor'

TIMEOUT = 0.3

POLL = 0.05

MIN_INTERVAL = 0.1

MAX_LINEAR_MMPS = 200.0

MAX_ANGULAR_RADPS = 1.5


# =====================================================
# 2. ROS2 运动控制服务
# =====================================================

class ROS2MotionService:

    def __init__(self, ros2, motion):

        self.ros2 = ros2

        self.motion = motion

        self.lock = motion.lock

        self._stop = Event()

        self._thread = None

        self._token = secrets.token_urlsafe(32)

        self._generation = None

        self._armed_at = 0.0

        self._sequence = None

        self._zero_seen = False

        self._last_sent_at = 0.0

        self._last_command = None

        self._reason = 'initialized'


    # =================================================
    # 3. 生命周期管理
    # =================================================

    def start(self):

        if self._thread is not None:

            raise RuntimeError(
                'Executor already started'
            )

        # 创建授权令牌文件，默认仅所有者可访问

        with tempfile.NamedTemporaryFile(
            mode='w',
            dir=TOKEN_PATH.parent,
            delete=False
        ) as f:

            f.write(self._token + '\n')

            token_file = f.name

        os.replace(token_file, TOKEN_PATH)

        self._thread = Thread(
            target=self._run,
            name='ros2-motion',
            daemon=True
        )

        self._thread.start()


    def stop(self):

        self._stop.set()

        if self._thread is not None:

            self._thread.join(timeout=4.0)

            if self._thread.is_alive():

                logger.error(
                    'ROS2 motion worker still stopping'
                )

        TOKEN_PATH.unlink(missing_ok=True)


    # =================================================
    # 4. 授权与消息检查
    # =================================================

    def authorized(self, payload):

        token = (
            payload.get('token')
            if isinstance(payload, dict)
            else None
        )

        return (
            isinstance(token, str)
            and hmac.compare_digest(
                token.encode('utf-8'),
                self._token.encode('utf-8')
            )
        )


    def _owns(self):

        return self.motion.owns(
            'ros2',
            OWNER
        )


    @staticmethod
    def _zero(cmd):

        return (
            abs(cmd['linear_mmps']) <= 1e-6
            and abs(cmd['angular_radps']) <= 1e-6
        )


    @staticmethod
    def _fresh(cmd):

        if not isinstance(cmd, dict):

            return False

        try:

            age = (
                time.monotonic()
                - cmd['received_at']
            )

            return (
                0 <= age < TIMEOUT
                and type(cmd['generation']) is int
                and type(cmd['sequence']) is int
                and all(
                    type(cmd[k]) in (int, float)
                    and math.isfinite(cmd[k])
                    for k in (
                        'linear_mmps',
                        'angular_radps',
                        'received_at'
                    )
                )
            )

        except (
            KeyError,
            TypeError,
            ValueError,
            OverflowError
        ):

            return False


    # =================================================
    # 5. ROS2 控制权授权
    # =================================================

    def arm(self):

        with self.lock:

            if self._stop.is_set():

                raise RuntimeError(
                    'Executor is stopping'
                )

            if self.motion.is_claimed():

                raise RuntimeError(
                    'Release existing motion control first'
                )

            cmd = self.ros2.get_cmd_vel()

            if (
                not self._fresh(cmd)
                or not self._zero(cmd)
            ):

                raise RuntimeError(
                    'Publish fresh zero cmd_vel before arming'
                )

            self.motion.acquire(
                'ros2',
                OWNER
            )

            try:

                latest = self.ros2.get_cmd_vel()

                if (
                    not self._fresh(latest)
                    or not self._zero(latest)
                    or latest['generation']
                    != cmd['generation']
                ):

                    raise RuntimeError(
                        'Zero stream or ROS2 connection '
                        'changed during arm'
                    )

                self._generation = cmd['generation']

                self._armed_at = time.monotonic()

                self._sequence = latest['sequence']

                self._zero_seen = False

                self._last_sent_at = 0.0

                self._last_command = None

                self._reason = 'waiting_for_fresh_zero'

            except Exception:

                self._disarm('arm_failed')

                raise

            return self.status()


    # =================================================
    # 6. 撤销控制权
    # =================================================

    def _disarm(self, reason):

        self._reason = reason

        if self._owns():

            self.motion.disable_and_release(
                reason
            )


    def disarm(self, reason='manual_disarm'):

        with self.lock:

            self._disarm(reason)

            return self.status()


    # =================================================
    # 7. 读取并限制速度指令
    # =================================================

    def _read(self):

        if self._stop.is_set():

            raise RuntimeError(
                'executor_stopping'
            )

        cmd = self.ros2.get_cmd_vel()

        if not self._fresh(cmd):

            raise RuntimeError(
                'cmd_vel_invalid_or_timeout'
            )

        if cmd['generation'] != self._generation:

            raise RuntimeError(
                'bridge_generation_changed'
            )

        if cmd['sequence'] < self._sequence:

            raise RuntimeError(
                'cmd_vel_sequence_reversed'
            )

        if (
            cmd['sequence'] == self._sequence
            or cmd['received_at'] <= self._armed_at
        ):

            return None

        if (
            not self._zero_seen
            and not self._zero(cmd)
        ):

            raise RuntimeError(
                'fresh_zero_required_after_arm'
            )

        # 等比例限制线速度和角速度
        # 保持机器人运动曲率

        v = cmd['linear_mmps']

        w = cmd['angular_radps']

        scale = min(
            1.0,
            MAX_LINEAR_MMPS / max(abs(v), 1e-12),
            MAX_ANGULAR_RADPS / max(abs(w), 1e-12)
        )

        return {
            **cmd,
            'linear_mmps': v * scale,
            'angular_radps': w * scale
        }


    # =================================================
    # 8. 控制周期
    # =================================================

    def tick(self):

        with self.lock:

            if (
                not self._owns()
                or self._stop.is_set()
            ):

                return

            self.motion.check_timeout()

            if not self._owns():

                self._reason = (
                    'motion_lease_expired_or_mcu_not_ready'
                )

                return

            try:

                cmd = self._read()

                if cmd is None:

                    # 禁止重复消息刷新 MCU 看门狗

                    return

                stopping = (
                    self._zero(cmd)
                    and (
                        self._last_command is None
                        or not self._zero(
                            self._last_command
                        )
                    )
                )

                # 零速度停止指令不受普通下发频率限制

                if (
                    not stopping
                    and time.monotonic()
                    - self._last_sent_at < MIN_INTERVAL
                ):

                    return

                applied = self.motion.apply_ros2(
                    OWNER,
                    self._read
                )

                self._sequence = applied['sequence']

                self._zero_seen = True

                self._last_sent_at = time.monotonic()

                self._last_command = {
                    k: applied[k]
                    for k in (
                        'linear_mmps',
                        'angular_radps',
                        'sequence'
                    )
                }

                self._reason = 'command_applied'

            except Exception as exc:

                logger.warning(
                    'ROS2 motion stopped: %s',
                    exc
                )

                try:

                    self._disarm(str(exc))

                except Exception:

                    logger.exception(
                        'ROS2 safety disable failed; '
                        'MCU watchdog remains active'
                    )


    # =================================================
    # 9. 独立运动控制线程
    # =================================================

    def _run(self):

        while not self._stop.is_set():

            self.tick()

            self._stop.wait(POLL)


    # =================================================
    # 10. 运动控制状态
    # =================================================

    def status(self):

        with self.lock:

            active = self._owns()

            return {

                'armed': active,

                'fresh_zero_seen': (
                    active and self._zero_seen
                ),

                'worker_running': (
                    self._thread is not None
                    and self._thread.is_alive()
                ),

                'generation': (
                    self._generation
                    if active
                    else None
                ),

                'last_command': (
                    self._last_command
                    if active
                    else None
                ),

                'last_reason': (
                    self._reason
                    if active
                    else self.motion.get_status()[
                        'last_reason'
                    ]
                ),

                'max_linear_mmps': MAX_LINEAR_MMPS,

                'max_angular_radps': MAX_ANGULAR_RADPS,

                'command_timeout_ms': int(
                    TIMEOUT * 1000
                )
            }

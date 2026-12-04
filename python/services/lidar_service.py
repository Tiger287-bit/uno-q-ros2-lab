"""
@description : UNO Q 雷达采集服务
             : 帧读取、CRC校验、去重及ROS2消息提交
"""

import logging
import time
import uuid

from services.lidar_frame import decode_lidar_frame


logger = logging.getLogger(__name__)


# =====================================================
# 1. 雷达读取配置
# =====================================================

# 初始读取频率，静态验收后可提高至5Hz。
LIDAR_POLL_HZ = 5.0

# 动态阶段优先保证运动控制通信。
LIDAR_DYNAMIC_POLL_HZ = 3.0

# 动态扫描实验开关，默认关闭。
LIDAR_DYNAMIC_TEST = True

# 动态读取最大RPC响应时间，单位s。
LIDAR_DYNAMIC_RPC_TIMEOUT = 0.12

LIDAR_POLL_INTERVAL = 1.0 / LIDAR_POLL_HZ

# 包含估算通信延迟的最大帧结束年龄。
LIDAR_MAX_AGE_MS = 300


# =====================================================
# 2. 雷达采集服务
# =====================================================

class LidarService:

    def __init__(self, mcu_service, ros2_service):
        """
        @description : 初始化雷达采集服务
        @param mcu_service  : MCU通信服务
        @param ros2_service : ROS2通信服务
        """

        self._mcu = mcu_service
        self._ros2 = ros2_service

        self._session_id = uuid.uuid4().hex

        self._next_poll = 0.0

        self._last_sequence = None

        self._last_stamp_ns = None

        self._last_publish_at = None

        self._fault = None

        self._status = "waiting"

        self._calls = 0
        self._published = 0
        self._duplicates = 0
        self._empty = 0
        self._busy = 0
        self._skipped = 0
        self._stale = 0
        self._errors = 0

        self._latency_ms = None

        self._latest = None

        # 导航安全层使用最近一次完整扫描。
        self._nav_scan = None

    def tick(self, eligible, dynamic=False):
        """
        @description : 执行一次非追赶式雷达读取调度
        @param eligible : 是否满足安全读取条件
        @param dynamic  : 是否处于动态扫描实验
        @return         : true 表示新帧已进入发送缓存
        """

        if self._fault is not None:
            return False

        if not eligible:

            self._status = "paused"

            return False

        if not self._ros2.get_status()["connected"]:

            self._status = "waiting_ros2"

            return False

        now = time.monotonic()

        if now < self._next_poll:
            return False

        # 不积压过期请求，不进行补偿式连续调用。
        interval = (
            1.0 / LIDAR_DYNAMIC_POLL_HZ
            if dynamic
            else LIDAR_POLL_INTERVAL
        )

        self._next_poll = now + interval

        self._status = "reading"

        try:

            result = self._mcu.try_read_lidar_frame(
                timeout=(
                    LIDAR_DYNAMIC_RPC_TIMEOUT
                    if dynamic
                    else 0.25
                )
            )

            if result is None:

                self._busy += 1
                self._status = "busy"

                return False

            packet, latency_ms = result

            received_ns = time.time_ns()

            self._calls += 1

            self._latency_ms = round(
                latency_ms, 3
            )

            frame = decode_lidar_frame(packet)

            if frame is None:

                self._empty += 1
                self._status = "waiting_frame"

                return False

            sequence = frame["sequence"]

            if self._last_sequence is not None:

                if sequence < self._last_sequence:

                    raise RuntimeError(
                        "LiDAR frame sequence moved backward"
                    )

                if sequence == self._last_sequence:

                    self._duplicates += 1
                    self._status = "duplicate"

                    return False

                self._skipped += (
                    sequence - self._last_sequence - 1
                )

            self._last_sequence = sequence

            # 以半程RPC耗时估算MCU响应后的传输延迟。
            # 这不是硬件同步时间戳。
            estimated_age_ms = (
                frame["age_ms"] + latency_ms / 2.0
            )

            if estimated_age_ms > LIDAR_MAX_AGE_MS:

                self._stale += 1
                self._status = "stale"

                return False

            # 估算完整扫描的起始时间。
            stamp_ns = received_ns - int(
                (
                    estimated_age_ms
                    + frame["period_ms"]
                ) * 1_000_000
            )

            if (
                self._last_stamp_ns is not None
                and stamp_ns <= self._last_stamp_ns
            ):

                self._stale += 1
                self._status = "stale_timestamp"

                return False

            snapshot = {
                "schema_version": 1,
                "session_id": self._session_id,
                "sequence": sequence,
                "stamp_ns": stamp_ns,
                "period_ms": frame["period_ms"],
                "ranges_mm": frame["ranges_mm"],
                "observed": frame["observed"]
            }

            if not self._ros2.publish_lidar_snapshot(
                snapshot
            ):

                self._status = "publish_unavailable"

                return False

            # 包含整圈扫描时间及估算传输延迟。
            self._nav_scan = (
                time.monotonic() -
                (
                    estimated_age_ms +
                    frame["period_ms"]
                ) / 1000.0,
                tuple(frame["ranges_mm"]),
                tuple(frame["observed"])
            )

            self._last_stamp_ns = stamp_ns

            self._published += 1

            self._last_publish_at = (
                time.monotonic()
            )

            self._latest = {
                "sequence": sequence,
                "period_ms": frame["period_ms"],
                "nodes": frame["nodes"],
                "observed_bins": frame["observed_bins"],
                "valid_bins": frame["valid_bins"],
                "estimated_age_ms": round(
                    estimated_age_ms, 3
                )
            }

            self._status = "streaming"

            return True

        except Exception as error:

            # 雷达异常不能触发无限重试或阻塞底盘。
            # 本阶段故障锁定，重启应用后重新验证。
            self._errors += 1

            self._fault = (
                f"{type(error).__name__}: {error}"
            )

            self._status = "error"

            logger.warning(
                "LiDAR service stopped: %s",
                self._fault
            )

            return False

    def get_status(self):
        """
        @description : 获取雷达服务诊断信息
        @return      : 雷达通信及最近扫描帧状态
        """

        published_at = self._last_publish_at

        age_ms = (
            round(
                (time.monotonic() - published_at)
                * 1000.0,
                1
            )
            if published_at is not None
            else None
        )

        return {
            "status": self._status,
            "fault": self._fault,
            "static_only": not LIDAR_DYNAMIC_TEST,
            "dynamic_test_enabled": LIDAR_DYNAMIC_TEST,
            "dynamic_poll_hz": LIDAR_DYNAMIC_POLL_HZ,
            "poll_hz": LIDAR_POLL_HZ,
            "rpc_calls": self._calls,
            "enqueued_frames": self._published,
            "duplicates": self._duplicates,
            "empty_frames": self._empty,
            "busy_skips": self._busy,
            "skipped_sequences": self._skipped,
            "stale_frames": self._stale,
            "errors": self._errors,
            "rpc_latency_ms": self._latency_ms,
            "last_enqueue_age_ms": age_ms,
            "latest": self._latest
        }

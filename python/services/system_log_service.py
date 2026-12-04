"""
@description : UNO Q统一系统日志服务
             : 异步采集、环形缓存、滚动存储
"""

import json
import logging
import queue
import re
import time
import uuid

from pathlib import Path
from collections import deque
from threading import Thread, Lock


MAX_RECORDS = 2000
MAX_QUEUE = 512

# 当前文件及4个历史文件，最多约25MiB。
MAX_FILE_BYTES = 5 * 1024 * 1024
MAX_FILES = 5


class SystemLogHandler(logging.Handler):

    def __init__(self, service):

        super().__init__(logging.INFO)

        self.service = service

    def emit(self, record):
        """
        @description : 非阻塞提交应用日志
        @param record : Python原始日志记录
        """

        if not (
            record.name == "motor_pid_lab"
            or record.name.startswith("services.")
        ):
            return

        try:
            self.service.pending.put_nowait(record)

        except queue.Full:
            self.service.dropped += 1


class SystemLogService:

    def __init__(self):

        self.pending = queue.Queue(MAX_QUEUE)

        self.records = deque(maxlen=MAX_RECORDS)

        self.lock = Lock()

        self.session = uuid.uuid4().hex

        self.sequence = 0

        self.dropped = 0
        self.suppressed = 0

        self.previous_states = {}

        self.last_key = None
        self.last_at = 0.0

        self.directory = (
            Path(__file__).resolve().parent.parent
            / ".system_logs"
        )

        self.file = self.directory / "system.jsonl"

        self.storage = "initializing"

        self.handler = SystemLogHandler(self)

        self.thread = None

    @staticmethod
    def sanitize(value):
        """
        @description : 限制日志长度并隐藏常见敏感字段
        """

        text = str(value)

        text = re.sub(
            r"(?i)(token|password|secret|api_key)"
            r"(\s*[:=]\s*)[^\s,;]+",
            r"\1\2[REDACTED]",
            text
        )

        if text.startswith((
            "Client connected:",
            "Client disconnected:"
        )):
            text = text.split(":", 1)[0]

        return text[:1600]

    @staticmethod
    def module_name(name, message):
        """
        @description : 根据日志来源进行模块分类
        """

        value = (name + " " + message).lower()

        for module, keywords in (
            ("NAVIGATION", ("navigation", "导航")),
            ("SLAM", ("slam", "地图", "mapping")),
            ("VISION", ("vision", "camera", "摄像头")),
            ("LIDAR", ("lidar", "雷达")),
            ("ODOMETRY", ("odometry", "ekf", "里程计")),
            ("ROS2", ("ros2", "ros 2", "joystick")),
            ("MOTION", ("motion", "motor disable", "停车")),
            ("MCU", ("mcu", "rpc", "telemetry")),
            ("WEBUI", ("client connected", "client disconnected"))
        ):
            if any(word in value for word in keywords):
                return module

        return "SYSTEM"

    def start(self, sampler=None):
        """
        @description : 启动后台日志采集线程
        @param sampler : 可选只读状态采样函数
        """

        if self.thread is not None:
            return

        logging.getLogger().addHandler(self.handler)

        self.thread = Thread(
            target=self.worker,
            args=(sampler,),
            name="system-log-worker",
            daemon=True
        )

        self.thread.start()

    def append(self, level, module, message,
               context=None, timestamp=None, persist=True):
        """
        @description : 添加结构化日志
        """

        message = self.sanitize(message)

        context = {
            str(k)[:64]: self.sanitize(v)[:300]
            for k, v in (context or {}).items()
        }

        key = (level, module, message)

        now = time.monotonic()

        with self.lock:

            # 短时间内完全相同的相邻日志合并。
            if (
                persist and key == self.last_key
                and now - self.last_at < 2.0
            ):
                self.suppressed += 1
                return

            self.last_key = key
            self.last_at = now

            self.sequence += 1

            entry = {
                "id": self.sequence,
                "timestamp": (
                    timestamp
                    if timestamp is not None
                    else time.time()
                ),
                "level": level,
                "module": module,
                "message": message,
                "context": context
            }

            self.records.append(entry)

        if persist:
            self.write_file(entry)

    def write_file(self, entry):
        """
        @description : 后台线程滚动写入JSONL日志
        """

        if self.storage != "ready":
            return

        try:

            line = json.dumps(
                entry,
                ensure_ascii=False
            ) + "\n"

            if (
                self.file.exists()
                and self.file.stat().st_size
                    + len(line.encode("utf-8"))
                    > MAX_FILE_BYTES
            ):

                for i in range(MAX_FILES - 1, 0, -1):

                    source = (
                        self.file if i == 1 else
                        Path(f"{self.file}.{i - 1}")
                    )

                    target = Path(f"{self.file}.{i}")

                    if source.exists():
                        source.replace(target)

            with self.file.open(
                "a", encoding="utf-8"
            ) as fp:
                fp.write(line)

        except OSError:
            # 存储失败不影响日志内存缓存或机器人控制。
            self.storage = "memory_only"

    def load_history(self):
        """
        @description : 加载最近的历史日志
        """

        try:

            self.directory.mkdir(
                parents=True, exist_ok=True
            )

            with self.file.open(
                "a", encoding="utf-8"
            ):
                pass

            history = deque(maxlen=MAX_RECORDS)

            for index in range(MAX_FILES - 1, -1, -1):

                path = (
                    self.file if index == 0 else
                    Path(f"{self.file}.{index}")
                )

                if not path.exists():
                    continue

                with path.open(
                    encoding="utf-8",
                    errors="replace"
                ) as fp:

                    for line in fp:

                        try:
                            entry = json.loads(line)

                            if (
                                isinstance(entry, dict)
                                and "message" in entry
                            ):
                                history.append(entry)

                        except ValueError:
                            continue

            for entry in history:

                self.append(
                    entry.get("level", "INFO"),
                    entry.get("module", "SYSTEM"),
                    entry["message"],
                    entry.get("context", {}),
                    entry.get("timestamp"),
                    persist=False
                )

            self.storage = "ready"

        except Exception:
            self.storage = "memory_only"

    def worker(self, sampler):
        """
        @description : 异步处理日志及低频状态变化
        """

        self.load_history()

        self.append(
            "INFO", "SYSTEM",
            "系统日志服务启动",
            {"storage": self.storage}
        )

        next_sample = 0.0

        while True:

            try:

                record = self.pending.get(timeout=0.2)

            except queue.Empty:

                record = None

            if record is not None:

                try:

                    message = record.getMessage()

                    context = {
                        "logger": record.name,
                        "file": record.filename,
                        "line": record.lineno,
                        "function": record.funcName
                    }

                    if record.exc_info:

                        context["exception"] = (
                            record.exc_info[0].__name__
                        )

                    self.append(
                        record.levelname,
                        self.module_name(
                            record.name, message
                        ),
                        message,
                        context,
                        record.created
                    )

                except Exception:
                    self.dropped += 1

            now = time.monotonic()

            if sampler and now >= next_sample:

                next_sample = now + 1.0

                try:

                    states = sampler()

                    for module, event in states.items():

                        level, value, context = event

                        if (
                            self.previous_states.get(module)
                            == value
                        ):
                            continue

                        self.previous_states[module] = value

                        self.append(
                            level,
                            module,
                            str(value),
                            context
                        )

                except Exception:
                    # 日志采样异常不得影响主控制循环。
                    self.dropped += 1

    def query(self, payload: dict):
        """
        @description : 分批查询日志，避免重复传输
        @param payload : session及after游标
        @return : 日志记录和缓存状态
        """

        payload = (
            payload if isinstance(payload, dict) else {}
        )

        after = payload.get("after", 0)

        if (
            payload.get("session") != self.session
            or type(after) is not int
            or after < 0
        ):
            after = 0

        with self.lock:

            entries = [
                item for item in self.records
                if item["id"] > after
            ][:250]

            oldest = (
                self.records[0]["id"]
                if self.records else self.sequence + 1
            )

            return {
                "success": True,
                "session": self.session,
                "entries": entries,
                "oldest": oldest,
                "latest": self.sequence,
                "capacity": MAX_RECORDS,
                "dropped": self.dropped,
                "suppressed": self.suppressed,
                "storage": self.storage
            }

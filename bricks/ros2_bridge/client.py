"""
@description : 通用 ROS 2 WebSocket Bridge 客户端
             : 支持 Topic 发布、订阅及自动重连
"""

import copy
import json
import logging
import math
import os
import threading
import time

import websocket


logger = logging.getLogger(__name__)


# =====================================================
# 1. 通信参数
# =====================================================

DEFAULT_URL = "ws://ros2:9090"

CONNECT_TIMEOUT_S = 3.0

SEND_TIMEOUT_S = 1.0

RECV_TIMEOUT_S = 0.1

RECONNECT_MIN_S = 0.5

RECONNECT_MAX_S = 5.0

PING_INTERVAL_S = 5.0

PONG_TIMEOUT_S = 3.0

DEFAULT_MESSAGE_TTL_S = 0.5


# =====================================================
# 2. ROS 2 Bridge 客户端
# =====================================================

class Ros2Bridge:

    def __init__(self, url=None):

        self.url = url or os.getenv(
            "ROSBRIDGE_URL",
            DEFAULT_URL
        )

        # 线程与连接状态

        self._lock = threading.RLock()

        self._stop_event = threading.Event()

        self._connected_event = threading.Event()

        self._thread = None

        # Topic 注册信息

        self._publishers = {}

        self._subscribers = {}

        # 最新待发送消息及订阅缓存

        self._pending = {}

        self._latest = {}

        # 连接与消息编号

        self._generation = 0

        self._sequence = 0

        # 通信统计

        self._tx_count = 0

        self._rx_count = 0

        self._reconnect_count = 0

        self._last_error = None


    # =================================================
    # 3. Topic 注册
    # =================================================

    @staticmethod
    def _validate_topic(topic, message_type):
        """
        @description : 检查 Topic 名称与消息类型
        """

        if (
            not isinstance(topic, str)
            or not topic.startswith("/")
            or len(topic) <= 1
        ):

            raise ValueError(
                "An absolute ROS 2 topic is required."
            )

        if (
            not isinstance(message_type, str)
            or not message_type
        ):

            raise ValueError(
                "ROS 2 message type is required."
            )


    def _check_configurable(self):
        """
        @description : 运行期间禁止修改 Topic 注册表
        """

        if (
            self._thread is not None
            and self._thread.is_alive()
        ):

            raise RuntimeError(
                "Stop Ros2Bridge before changing topics."
            )


    def advertise(self, topic, message_type):
        """
        @description : 注册 ROS 2 Topic 发布器
        @param topic : Topic 名称
        @param message_type : ROS 2 消息类型
        """

        self._validate_topic(
            topic,
            message_type
        )

        with self._lock:

            self._check_configurable()

            self._publishers[topic] = message_type


    def subscribe(
        self,
        topic,
        message_type,
        throttle_rate_ms=0
    ):
        """
        @description : 注册 ROS 2 Topic 订阅器
        @param topic : Topic 名称
        @param message_type : ROS 2 消息类型
        @param throttle_rate_ms : 最小消息间隔，单位 ms
        """

        self._validate_topic(
            topic,
            message_type
        )

        if (
            type(throttle_rate_ms) is not int
            or throttle_rate_ms < 0
        ):

            raise ValueError(
                "Invalid throttle rate."
            )

        with self._lock:

            self._check_configurable()

            self._subscribers[topic] = {

                "type": message_type,

                "throttle_rate": throttle_rate_ms

            }


    # =================================================
    # 4. 生命周期管理
    # =================================================

    def start(self):
        """
        @description : 启动独立 WebSocket 通信线程
        """

        with self._lock:

            if (
                self._thread is not None
                and self._thread.is_alive()
            ):

                if self._stop_event.is_set():

                    raise RuntimeError(
                        "Previous worker is stopping."
                    )

                return

            self._stop_event.clear()

            self._connected_event.clear()

            self._pending.clear()

            self._latest.clear()

            self._thread = threading.Thread(

                target=self._worker,

                name="ros2-bridge-worker",

                daemon=True

            )

            self._thread.start()


    def stop(self, timeout=5.0):
        """
        @description : 停止通信线程并清除消息
        @return : true 表示线程已经停止
        """

        with self._lock:

            self._stop_event.set()

            self._connected_event.clear()

            self._pending.clear()

            self._latest.clear()

            thread = self._thread

        if thread is not None:

            thread.join(timeout)

            return not thread.is_alive()

        return True


    def is_connected(self):
        """
        @description : 获取 WebSocket 连接状态
        @return : true 表示通信已建立
        """

        return self._connected_event.is_set()


    def wait_connected(self, timeout=5.0):
        """
        @description : 等待 WebSocket 连接建立
        @param timeout : 最大等待时间，单位 s
        @return : true 表示连接成功
        """

        return self._connected_event.wait(
            timeout
        )


    # =================================================
    # 5. 消息发布
    # =================================================

    def publish(
        self,
        topic,
        message_type,
        message,
        ttl_s=DEFAULT_MESSAGE_TTL_S
    ):
        """
        @description : 提交最新 ROS 2 消息
        @param topic : Topic 名称
        @param message_type : ROS 2 消息类型
        @param message : 消息字典
        @param ttl_s : 待发送消息有效期
        @return : true 表示消息已进入发送缓存
        """

        if not isinstance(message, dict):

            raise TypeError(
                "ROS 2 message must be a dictionary."
            )

        if (
            not math.isfinite(ttl_s)
            or ttl_s <= 0
        ):

            raise ValueError(
                "Invalid message TTL."
            )

        # 提前序列化，避免调用者修改原始消息

        packet = json.dumps(

            {

                "op": "publish",

                "topic": topic,

                "msg": message

            },

            allow_nan=False,

            separators=(",", ":")

        )

        with self._lock:

            if self._publishers.get(topic) != message_type:

                raise ValueError(
                    f"Publisher not registered: {topic}"
                )

            if (
                not self.is_connected()
                or self._stop_event.is_set()
            ):

                return False

            # 同一个 Topic 只保留最新待发送消息

            self._pending[topic] = (

                packet,

                time.monotonic() + ttl_s

            )

            return True


    # =================================================
    # 6. 订阅消息读取
    # =================================================

    def get_latest(
        self,
        topic,
        max_age_s=1.0
    ):
        """
        @description : 获取最新有效订阅消息
        @param topic : Topic 名称
        @param max_age_s : 最大允许消息年龄
        @return : 消息快照或 None
        """

        if (
            not math.isfinite(max_age_s)
            or max_age_s <= 0
        ):

            raise ValueError(
                "Invalid message max age."
            )

        with self._lock:

            if not self.is_connected():

                return None

            snapshot = self._latest.get(topic)

            if snapshot is None:

                return None

            age = (

                time.monotonic()
                - snapshot["received_at"]

            )

            if age > max_age_s:

                return None

            result = copy.deepcopy(
                snapshot
            )

            result["age_ms"] = age * 1000.0

            return result


    # =================================================
    # 7. 状态查询
    # =================================================

    def get_status(self):
        """
        @description : 获取 ROS 2 Bridge 通信状态
        @return : 状态字典
        """

        with self._lock:

            return {

                "url": self.url,

                "connected": self.is_connected(),

                "worker_running": (

                    self._thread is not None
                    and self._thread.is_alive()

                ),

                "generation": self._generation,

                "reconnect_count": self._reconnect_count,

                "tx_count": self._tx_count,

                "rx_count": self._rx_count,

                "publishers": dict(
                    self._publishers
                ),

                "subscribers": copy.deepcopy(
                    self._subscribers
                ),

                "pending_count": len(
                    self._pending
                ),

                "last_error": self._last_error

            }


    # =================================================
    # 8. WebSocket 底层发送
    # =================================================

    @staticmethod
    def _send_json(ws, packet):

        ws.settimeout(
            SEND_TIMEOUT_S
        )

        ws.send(

            json.dumps(

                packet,

                allow_nan=False,

                separators=(",", ":")

            )

        )


    # =================================================
    # 9. 恢复 Topic 注册
    # =================================================

    def _register_topics(self, ws):
        """
        @description : 连接建立后恢复发布器与订阅器
        """

        with self._lock:

            publishers = dict(
                self._publishers
            )

            subscribers = copy.deepcopy(
                self._subscribers
            )

        for topic, message_type in publishers.items():

            if self._stop_event.is_set():

                return

            self._send_json(

                ws,

                {

                    "op": "advertise",

                    "id": f"pub:{topic}",

                    "topic": topic,

                    "type": message_type,

                    "latch": False,

                    "queue_size": 1

                }

            )

        for topic, config in subscribers.items():

            if self._stop_event.is_set():

                return

            self._send_json(

                ws,

                {

                    "op": "subscribe",

                    "id": f"sub:{topic}",

                    "topic": topic,

                    "type": config["type"],

                    "throttle_rate": config["throttle_rate"],

                    "queue_length": 1,

                    "compression": "none"

                }

            )


    # =================================================
    # 10. 发送待发布消息
    # =================================================

    def _flush_pending(self, ws):

        with self._lock:

            pending = self._pending

            self._pending = {}

        for packet, expires_at in pending.values():

            if self._stop_event.is_set():

                return

            if time.monotonic() >= expires_at:

                continue

            ws.settimeout(
                SEND_TIMEOUT_S
            )

            ws.send(packet)

            with self._lock:

                self._tx_count += 1


    # =================================================
    # 11. 接收消息
    # =================================================

    def _handle_message(self, raw):
        """
        @description : 解析 rosbridge JSON 消息
        """

        packet = json.loads(raw)

        if not isinstance(packet, dict):

            return

        operation = packet.get("op")

        if operation == "status":

            if packet.get("level") == "error":

                error = str(
                    packet.get("msg")
                )

                with self._lock:

                    self._last_error = error

                logger.warning(
                    "Rosbridge error: %s",
                    error
                )

            return

        if operation != "publish":

            return

        topic = packet.get("topic")

        message = packet.get("msg")

        if not isinstance(message, dict):

            return

        with self._lock:

            if (
                not self.is_connected()
                or self._stop_event.is_set()
                or topic not in self._subscribers
            ):

                return

            self._sequence += 1

            self._rx_count += 1

            self._latest[topic] = {

                "topic": topic,

                "message": message,

                "sequence": self._sequence,

                "generation": self._generation,

                "received_at": time.monotonic()

            }


    # =================================================
    # 12. WebSocket 心跳与通信循环
    # =================================================

    def _session_loop(self, ws):

        next_ping = (

            time.monotonic()
            + PING_INTERVAL_S

        )

        ping_token = None

        pong_deadline = 0.0

        while not self._stop_event.is_set():

            now = time.monotonic()

            # 检查 WebSocket 心跳响应

            if (
                ping_token is not None
                and now >= pong_deadline
            ):

                raise TimeoutError(
                    "Rosbridge pong timed out."
                )

            if (
                ping_token is None
                and now >= next_ping
            ):

                ping_token = str(
                    time.monotonic_ns()
                ).encode("ascii")

                ws.settimeout(
                    SEND_TIMEOUT_S
                )

                ws.ping(ping_token)

                pong_deadline = (

                    time.monotonic()
                    + PONG_TIMEOUT_S

                )

            # 发送最新待发布消息

            self._flush_pending(ws)

            # 接收 WebSocket 数据帧

            ws.settimeout(
                RECV_TIMEOUT_S
            )

            try:

                opcode, data = ws.recv_data(
                    control_frame=True
                )

            except websocket.WebSocketTimeoutException:

                continue

            if opcode == websocket.ABNF.OPCODE_CLOSE:

                raise ConnectionError(
                    "Rosbridge closed the connection."
                )

            if opcode == websocket.ABNF.OPCODE_PONG:

                if data == ping_token:

                    ping_token = None

                    next_ping = (

                        time.monotonic()
                        + PING_INTERVAL_S

                    )

                continue

            if opcode == websocket.ABNF.OPCODE_TEXT:

                self._handle_message(data)


    # =================================================
    # 13. 独立通信与自动重连线程
    # =================================================

    def _worker(self):
        """
        @description : 建立连接、恢复 Topic、
                     : 收发消息及自动重连
        """

        delay = RECONNECT_MIN_S

        while not self._stop_event.is_set():

            ws = None

            try:

                logger.info(
                    "Connecting ROS 2: %s",
                    self.url
                )

                ws = websocket.create_connection(

                    self.url,

                    timeout=CONNECT_TIMEOUT_S

                )

                self._register_topics(ws)

                with self._lock:

                    if self._stop_event.is_set():

                        return

                    if self._generation > 0:

                        self._reconnect_count += 1

                    self._generation += 1

                    self._latest.clear()

                    self._pending.clear()

                    self._last_error = None

                    self._connected_event.set()

                logger.info(
                    "ROS 2 WebSocket connected."
                )

                delay = RECONNECT_MIN_S

                self._session_loop(ws)

            except Exception as error:

                with self._lock:

                    self._last_error = (

                        f"{type(error).__name__}: "
                        f"{error}"

                    )

                if not self._stop_event.is_set():

                    logger.warning(
                        "ROS 2 connection lost: %s",
                        error
                    )

            finally:

                with self._lock:

                    self._connected_event.clear()

                    self._pending.clear()

                    self._latest.clear()

                if ws is not None:

                    try:

                        ws.shutdown()

                    except Exception:

                        pass

            if self._stop_event.wait(delay):

                break

            delay = min(

                delay * 2,

                RECONNECT_MAX_S

            )

        logger.info(
            "ROS 2 Bridge worker stopped."
        )
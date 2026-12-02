"""
@description : Motor PID Lab 应用层通信协议
             : 负责消息验证、构建及分发
"""

import json
import logging
import time


# =========================================
# 1. 协议配置
# =========================================

PROTOCOL_VERSION = 1

COMMAND_EVENT = "pid.command"

MESSAGE_EVENT = "pid.message"

MAX_REQUEST_ID_LENGTH = 128


logger = logging.getLogger(__name__)


# =========================================
# 2. 协议异常
# =========================================

class ProtocolError(Exception):

    """
    @description : 通信协议异常
    """

    def __init__(self, code, message):

        super().__init__(message)

        self.code = code


# =========================================
# 3. 获取时间戳
# =========================================

def get_timestamp():

    """
    @description : 获取 Unix 毫秒级时间戳
    @return : int，当前时间戳
    """

    return time.time_ns() // 1_000_000


# =========================================
# 4. 验证请求 ID
# =========================================

def is_valid_request_id(value):

    """
    @description : 验证请求 ID
    @param value : 待验证的 ID
    @return : bool，验证结果
    """

    return (

        isinstance(value, str)

        and bool(value.strip())

        and len(value) <= MAX_REQUEST_ID_LENGTH

    )


# =========================================
# 5. 创建标准消息
# =========================================

def create_message(
    message_type,
    payload=None,
    request_id=None
):

    """
    @description : 创建标准通信消息
    @param message_type : 消息类型
    @param payload : 消息负载
    @param request_id : 可选请求 ID
    @return : dict，标准通信消息
    """

    if (
        not isinstance(message_type, str)
        or not message_type.strip()
    ):

        raise ValueError(
            "Invalid message type."
        )

    if payload is None:

        payload = {}

    if not isinstance(payload, dict):

        raise TypeError(
            "Message payload must be a dictionary."
        )

    message = {

        "version": PROTOCOL_VERSION,

        "type": message_type,

        "timestamp": get_timestamp(),

        "payload": payload

    }

    if request_id is not None:

        if not is_valid_request_id(request_id):

            raise ValueError(
                "Invalid request ID."
            )

        message["request_id"] = request_id

    return message


# =========================================
# 6. 验证请求消息
# =========================================

def validate_request(message):

    """
    @description : 验证客户端请求
    @param message : 原始消息
    @return : dict，标准化消息
    """

    if not isinstance(message, dict):

        raise ProtocolError(
            "invalid_message",
            "Message must be a JSON object."
        )

    message_type = message.get("type")

    if (
        not isinstance(message_type, str)
        or not message_type.strip()
    ):

        raise ProtocolError(
            "invalid_message_type",
            "Message type is required."
        )

    # hello 和 command 必须显式声明版本
    default_version = (

        None

        if message_type in ("hello", "command")

        else PROTOCOL_VERSION

    )

    version = message.get(
        "version",
        default_version
    )

    if (
        type(version) is not int
        or version != PROTOCOL_VERSION
    ):

        raise ProtocolError(
            "unsupported_version",
            "Unsupported protocol version."
        )

    # 验证请求 ID
    if "request_id" in message:

        if not is_valid_request_id(
            message["request_id"]
        ):

            raise ProtocolError(
                "invalid_request_id",
                "Invalid request ID."
            )

    # 验证时间戳
    if "timestamp" in message:

        timestamp = message["timestamp"]

        if (
            type(timestamp) is not int
            or timestamp < 0
        ):

            raise ProtocolError(
                "invalid_timestamp",
                "Invalid timestamp."
            )

    payload = message.get(
        "payload",
        {}
    )

    if not isinstance(payload, dict):

        raise ProtocolError(
            "invalid_payload",
            "Payload must be a JSON object."
        )

    # 验证控制指令
    if message_type == "command":

        if "request_id" not in message:

            raise ProtocolError(
                "invalid_request_id",
                "Command request ID is required."
            )

        command = message.get("command")

        if (
            not isinstance(command, str)
            or not command.strip()
        ):

            raise ProtocolError(
                "invalid_command",
                "Command name is required."
            )

    # 检查 JSON 合法性
    try:

        json.dumps(
            message,
            allow_nan=False
        )

    except (
        ValueError,
        TypeError,
        RecursionError
    ) as error:

        raise ProtocolError(
            "invalid_json",
            "Message is not valid JSON."
        ) from error

    return {

        **message,

        "version": version,

        "payload": payload

    }


# =========================================
# 7. 消息分发
# =========================================

def dispatch_message(message, handlers):

    """
    @description : 验证消息并执行对应业务处理器
    @param message : 原始消息
    @param handlers : 消息处理器集合
    @return : dict，标准响应消息
    """

    request_id = None

    if isinstance(message, dict):

        candidate = message.get("request_id")

        if is_valid_request_id(candidate):

            request_id = candidate

    try:

        request = validate_request(message)

        handler = handlers.get(
            request["type"]
        )

        if handler is None:

            raise ProtocolError(
                "unsupported_message",
                f"Unsupported message type: {request['type']}"
            )

        response = handler(request)

        if (
            not isinstance(response, dict)
            or response.get("version") != PROTOCOL_VERSION
            or not isinstance(response.get("type"), str)
            or type(response.get("timestamp")) is not int
            or not isinstance(response.get("payload"), dict)
        ):

            raise ProtocolError(
                "invalid_response",
                "Business handler returned an invalid response."
            )

        # 自动关联原始请求 ID
        if (
            request_id is not None
            and "request_id" not in response
        ):

            response = {

                **response,

                "request_id": request_id

            }

        return response

    except ProtocolError as error:

        return create_message(
            "device.error",
            {
                "code": error.code,
                "message": str(error)
            },
            request_id
        )

    except Exception:

        logger.exception(
            "Unexpected protocol dispatch error."
        )

        return create_message(
            "device.error",
            {
                "code": "internal_error",
                "message": "Internal server error."
            },
            request_id
        )

"""
@description : Motor PID Lab 应用协议单元测试
"""

import unittest

from core.protocol import (
    create_message,
    dispatch_message
)


# =========================================
# 测试业务处理器
# =========================================

def handle_test(message):

    return create_message(

        "test.response",

        {
            "echo": message["payload"]
        }

    )


# =========================================
# 协议测试类
# =========================================

class TestProtocol(unittest.TestCase):

    def setUp(self):

        self.handlers = {
            "test": handle_test
        }


    def dispatch(self, message):

        return dispatch_message(
            message,
            self.handlers
        )


    def assert_error(self, message, code):

        response = self.dispatch(message)

        self.assertEqual(
            response["type"],
            "device.error"
        )

        self.assertEqual(
            response["payload"]["code"],
            code
        )

        return response


    # =====================================
    # 1. 正常消息测试
    # =====================================

    def test_valid_message(self):

        response = self.dispatch({

            "version": 1,

            "type": "test",

            "payload": {
                "value": 100
            }

        })

        self.assertEqual(
            response["type"],
            "test.response"
        )

        self.assertEqual(
            response["payload"]["echo"]["value"],
            100
        )

        self.assertIs(
            type(response["timestamp"]),
            int
        )


    # =====================================
    # 2. 请求 ID 关联测试
    # =====================================

    def test_request_id_is_preserved(self):

        response = self.dispatch({

            "type": "test",

            "request_id": "test-001"

        })

        self.assertEqual(
            response["request_id"],
            "test-001"
        )


    # =====================================
    # 3. 诊断消息默认版本测试
    # =====================================

    def test_diagnostic_default_version(self):

        response = self.dispatch({
            "type": "test"
        })

        self.assertEqual(
            response["type"],
            "test.response"
        )


    # =====================================
    # 4. 非对象消息测试
    # =====================================

    def test_non_object(self):

        self.assert_error(
            [],
            "invalid_message"
        )


    # =====================================
    # 5. 缺少消息类型测试
    # =====================================

    def test_missing_type(self):

        self.assert_error(
            {},
            "invalid_message_type"
        )


    # =====================================
    # 6. 非法协议版本测试
    # =====================================

    def test_invalid_version(self):

        for version in (2, True, "1", None):

            with self.subTest(version=version):

                self.assert_error(

                    {
                        "version": version,
                        "type": "test"
                    },

                    "unsupported_version"

                )


    # =====================================
    # 7. 握手必须声明版本
    # =====================================

    def test_hello_requires_version(self):

        self.assert_error(

            {
                "type": "hello"
            },

            "unsupported_version"

        )


    # =====================================
    # 8. 非法消息负载测试
    # =====================================

    def test_invalid_payload(self):

        self.assert_error(

            {
                "type": "test",
                "payload": []
            },

            "invalid_payload"

        )


    # =====================================
    # 9. 非法请求 ID 测试
    # =====================================

    def test_invalid_request_id(self):

        response = self.assert_error(

            {
                "type": "test",
                "request_id": " "
            },

            "invalid_request_id"

        )

        self.assertNotIn(
            "request_id",
            response
        )


    # =====================================
    # 10. 非法时间戳测试
    # =====================================

    def test_invalid_timestamp(self):

        self.assert_error(

            {
                "type": "test",
                "timestamp": -1
            },

            "invalid_timestamp"

        )


    # =====================================
    # 11. 非法 JSON 数值测试
    # =====================================

    def test_nonfinite_json(self):

        self.assert_error(

            {
                "type": "test",
                "payload": {
                    "value": float("nan")
                }
            },

            "invalid_json"

        )


    # =====================================
    # 12. 未知消息类型测试
    # =====================================

    def test_unknown_message(self):

        response = self.assert_error(

            {
                "type": "unknown",
                "request_id": "unknown-1"
            },

            "unsupported_message"

        )

        self.assertEqual(
            response["request_id"],
            "unknown-1"
        )


    # =====================================
    # 13. 控制指令必须包含请求 ID
    # =====================================

    def test_command_requires_request_id(self):

        self.assert_error(

            {
                "version": 1,
                "type": "command",
                "command": "motor.stop_all"
            },

            "invalid_request_id"

        )


    # =====================================
    # 14. 未启用控制指令测试
    # =====================================

    def test_command_not_enabled(self):

        self.assert_error(

            {
                "version": 1,
                "type": "command",
                "request_id": "cmd-1",
                "command": "motor.stop_all"
            },

            "unsupported_message"

        )


    # =====================================
    # 15. 业务处理器异常测试
    # =====================================

    def test_handler_failure(self):

        def broken_handler(message):

            raise RuntimeError(
                "internal detail"
            )

        with self.assertLogs(
            "core.protocol",
            level="ERROR"
        ):

            response = dispatch_message(

                {
                    "type": "test"
                },

                {
                    "test": broken_handler
                }

            )

        self.assertEqual(
            response["payload"]["code"],
            "internal_error"
        )

        # 确保内部异常详情没有泄露给客户端
        self.assertNotIn(
            "internal detail",
            response["payload"]["message"]
        )


if __name__ == "__main__":

    unittest.main()

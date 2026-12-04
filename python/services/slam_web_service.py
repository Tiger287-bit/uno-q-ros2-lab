"""
@description : WebUI与ROS2 SLAM管理器接口代理
"""

import json
import urllib.request


class SlamWebService:

    BASE_URL = "http://ros2:8091"

    def request(self, path, payload=None):
        """
        @description : 访问ROS2 Brick内部管理接口
        @param path : 固定API路径
        @param payload : POST请求数据
        @return : 管理器响应
        """

        try:

            data = None

            if payload is not None:

                data = json.dumps(
                    payload,
                    allow_nan=False
                ).encode()

            request = urllib.request.Request(
                self.BASE_URL + path,
                data=data,
                headers={
                    "Content-Type": "application/json"
                }
            )

            with urllib.request.urlopen(
                request,
                timeout=90 if data else 4
            ) as response:

                content = response.read(
                    4 * 1024 * 1024 + 1
                )

                if len(content) > 4 * 1024 * 1024:
                    raise RuntimeError("SLAM response too large")

                return json.loads(content)

        except Exception as error:

            return {
                "success": False,
                "message": f"SLAM管理器通信失败: {error}"
            }

    def status(self):

        return self.request("/status")

    def get_map(self):

        return self.request("/map")

    def action(self, payload):

        return self.request("/action", payload)

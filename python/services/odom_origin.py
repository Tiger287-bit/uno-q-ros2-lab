"""
@description : 轮式里程计统一原点管理
"""

import math

from services.wheel_imu_ekf import wrap, finite


class OdomOrigin:

    def __init__(self):

        self.x0 = 0.0
        self.y0 = 0.0
        self.yaw0 = 0.0

        # 每次重置原点后递增
        self.origin_id = 0

        self.last_total = None

        self.error = None


    @staticmethod
    def valid_pose(odom):
        """
        @description : 检查原始里程计是否有效
        @param odom : 原始里程计状态
        @return : true 表示数据有效
        """

        return (
            isinstance(odom, dict)
            and odom.get("valid") is True
            and all(
                finite(odom.get(key))
                for key in (
                    "x_m",
                    "y_m",
                    "yaw_rad",
                    "total_distance_m"
                )
            )
            and odom["total_distance_m"] >= 0
        )


    def reset(self, odom):
        """
        @description : 将当前机器人位姿设置为新原点
        @param odom : MCU 原始里程计状态
        @return : 新原点编号
        """

        if not self.valid_pose(odom):

            raise ValueError(
                "Invalid raw wheel odometry."
            )

        self.x0 = odom["x_m"]

        self.y0 = odom["y_m"]

        self.yaw0 = odom["yaw_rad"]

        self.last_total = odom["total_distance_m"]

        self.error = None

        self.origin_id += 1

        return self.origin_id


    def transform(self, odom):
        """
        @description : 将原始位姿转换到当前原点坐标系
        @param odom : MCU 原始里程计
        @return : 转换后的里程计状态
        """

        if not self.valid_pose(odom):

            if self.last_total is not None:

                self.error = "raw_odom_invalid"

            return {
                "valid": False,
                "origin_id": self.origin_id,
                "error": "raw_odom_invalid"
            }

        total = odom["total_distance_m"]

        # 检测 MCU 累计里程异常复位

        if self.last_total is not None:

            tolerance = max(
                0.0005,
                2e-6 * self.last_total
            )

            if total < self.last_total - tolerance:

                self.error = "raw_odom_discontinuity"

        if self.error is not None:

            return {
                "valid": False,
                "origin_id": self.origin_id,
                "error": self.error
            }

        self.last_total = total

        dx = odom["x_m"] - self.x0

        dy = odom["y_m"] - self.y0

        c = math.cos(self.yaw0)

        s = math.sin(self.yaw0)

        yaw = wrap(
            odom["yaw_rad"] - self.yaw0
        )

        result = dict(odom)

        result.update({

            "x_m": c * dx + s * dy,

            "y_m": -s * dx + c * dy,

            "yaw_rad": yaw,

            "yaw_deg": math.degrees(yaw),

            "origin_id": self.origin_id,

            "frame_id": "odom",

            "child_frame_id": "base_footprint"

        })

        return result
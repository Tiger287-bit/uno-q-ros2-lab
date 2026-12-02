
"""
@description : Motor PID Lab 编码器实时数据服务
              : 负责双轮编码器采样、CPS、RPM 和线速度计算
"""

import math
import time


# =========================================
# 1. 硬件参数
# =========================================

# 编码器每圈计数
ENCODER_CPR = 3304

# 车轮直径，单位 m
WHEEL_DIAMETER = 0.065


# =========================================
# 2. 编码器遥测服务
# =========================================

class EncoderTelemetryService:

    """
    @description : 编码器实时数据处理服务
    """

    def __init__(self):
        self.reset()

    # =====================================
    # 3. 重置采样状态
    # =====================================

    def reset(self):

        """
        @description : 清除上一次采样记录
        """

        self._previous_sample = None

    # =====================================
    # 4. 计算电机运动参数
    # =====================================

    def calculate_motor_speed(
        self,
        count_delta,
        dt
    ):

        """
        @description : 根据编码器计数变化计算 CPS、RPM 和线速度
        @param count_delta : 编码器计数变化量
        @param dt           : 采样时间间隔，单位 s
        @return             : 电机速度数据字典
        """

        cps = count_delta / dt

        rpm = (
            cps * 60.0 / ENCODER_CPR
        )

        linear_speed = (
            rpm * math.pi * WHEEL_DIAMETER / 60.0
        )

        return {

            "cps": round(cps, 2),

            "rpm": round(rpm, 3),

            "linear_speed_mps": round(
                linear_speed,
                5
            )

        }

    # =====================================
    # 5. 更新编码器数据
    # =====================================

    def update(self, counts):

        """
        @description : 根据累计编码器计数计算双轮实时速度
        @param counts : MCU 编码器数据字典
        @return       : dict，实时编码器数据
        """

        if not isinstance(counts, dict):

            raise TypeError(
                "Encoder counts must be a dictionary."
            )

        m1_count = counts.get("m1_count")

        m2_count = counts.get("m2_count")

        rpc_latency = counts.get("latency_ms")

        if (
            type(m1_count) is not int
            or type(m2_count) is not int
        ):

            raise ValueError(
                "Invalid encoder count values."
            )

        if (
            type(rpc_latency) not in (int, float)
            or not math.isfinite(rpc_latency)
            or rpc_latency < 0
        ):

            raise ValueError(
                "Invalid RPC latency."
            )

        current_time = time.monotonic()

        sample_interval = None

        sample_rate = None

        m1_speed = {
            "cps": None,
            "rpm": None,
            "linear_speed_mps": None
        }

        m2_speed = {
            "cps": None,
            "rpm": None,
            "linear_speed_mps": None
        }

        previous = self._previous_sample

        # 第一次采样只建立基准
        if previous is not None:

            (
                previous_time,
                previous_m1,
                previous_m2
            ) = previous

            dt = current_time - previous_time

            if dt > 0:

                sample_interval = round(
                    dt * 1000,
                    3
                )

                sample_rate = round(
                    1.0 / dt,
                    2
                )

                # M1 右轮速度
                m1_speed = self.calculate_motor_speed(
                    m1_count - previous_m1,
                    dt
                )

                # M2 左轮速度
                m2_speed = self.calculate_motor_speed(
                    m2_count - previous_m2,
                    dt
                )

        # 保存当前采样
        self._previous_sample = (
            current_time,
            m1_count,
            m2_count
        )

        # =================================
        # 6. 生成标准遥测数据
        # =================================

        return {

            "status": "ready",

            "sample_interval_ms": sample_interval,

            "sample_rate_hz": sample_rate,

            "rpc_latency_ms": round(
                float(rpc_latency),
                3
            ),

            "motors": {

                "M1": {

                    "side": "right",

                    "encoder_count": m1_count,

                    **m1_speed

                },

                "M2": {

                    "side": "left",

                    "encoder_count": m2_count,

                    **m2_speed

                }

            }

        }

"""
@description : 二维轮式里程计与 IMU 增量融合 EKF
"""

import math


# =====================================================
# 1. 基础配置
# =====================================================

WHEEL_BASE_M = 0.1535

MAX_GAP_S = 0.5

# 位移过程噪声
DISTANCE_NOISE = 0.003

DISTANCE_SCALE = 0.03

# 轮式航向过程噪声
WHEEL_YAW_NOISE = 0.04

WHEEL_YAW_SCALE = 0.08

# IMU 航向观测噪声
IMU_YAW_NOISE = 0.025


# =====================================================
# 静止检测与零运动约束
# =====================================================

# 双轮累计位移变化阈值，单位 m
STATIONARY_WHEEL_EPS_M = 0.000001

# IMU 最大静止角速度，单位 rad/s
STATIONARY_GYRO_RADPS = 0.015

# 连续静止确认时间，单位 s
STATIONARY_DWELL_S = 0.5

# 静止状态残余过程噪声系数
STATIONARY_DISTANCE_NOISE = 0.0003

STATIONARY_YAW_NOISE = 0.003


# =====================================================
# 2. 数学辅助函数
# =====================================================

def wrap(angle):
    """
    @description : 将角度归一化至 [-π, π)
    @param angle : 输入角度，单位 rad
    @return : 归一化角度
    """

    return (
        (angle + math.pi) %
        (2 * math.pi)
    ) - math.pi


def finite(value):
    """
    @description : 检查数值是否有效
    @param value : 输入数值
    @return : true 表示有效
    """

    return (
        type(value) in (int, float)
        and math.isfinite(value)
    )


def matmul(a, b):
    """
    @description : 矩阵乘法
    @param a : 左矩阵
    @param b : 右矩阵
    @return : 矩阵乘积
    """

    return [
        [
            sum(
                x * y
                for x, y in zip(row, col)
            )
            for col in zip(*b)
        ]
        for row in a
    ]


def transpose(a):
    """
    @description : 矩阵转置
    @param a : 输入矩阵
    @return : 转置后的矩阵
    """

    return [
        list(col)
        for col in zip(*a)
    ]


def arc_terms(angle):
    """
    @description : 计算圆弧 sinc 系数及其导数
    @param angle : 旋转增量，单位 rad
    @return : sinc 系数及其导数
    """

    h = angle / 2.0

    if abs(h) < 1e-4:

        return (
            1.0 - h * h / 6.0,
            -h / 6.0
        )

    return (
        math.sin(h) / h,

        (
            h * math.cos(h) -
            math.sin(h)
        ) / (2 * h * h)
    )


# =====================================================
# 3. 轮式里程计与 IMU 融合
# =====================================================

class WheelImuEKF:

    """
    @description : 基于轮式位移和 IMU 航向增量的二维 EKF
    """

    def __init__(self):

        self.reset()


    # =================================================
    # 3.1 状态初始化
    # =================================================

    def reset(self):
        """
        @description : 清除融合状态，下一帧建立基准
        """

        # 状态向量
        # [x, y, yaw]

        self.pose = [
            0.0,
            0.0,
            0.0
        ]

        # 初始协方差矩阵

        self.P = [
            [
                1e-6 if i == j else 0.0
                for j in range(3)
            ]
            for i in range(3)
        ]

        # 历史采样状态

        self.previous = None

        self.previous_imu = None

        # 运行状态

        self.valid = False

        self.fault = None

        self.mode = "waiting"

        # 实际运动速度

        self.linear_mps = None

        self.angular_radps = None

        # 采样周期

        self.dt = None

        # 卡尔曼增益

        self.gain = 0.0

        # 观测残差

        self.innovation = None

        # 有效更新次数

        self.sample_count = 0

        # 静止状态及连续静止时间

        self.stationary = False

        self.stationary_duration_s = 0.0


    # =================================================
    # 3.2 状态失效处理
    # =================================================

    def invalidate(self, reason):
        """
        @description : 采样连续性丢失，锁定失效直到显式重置
        @param reason : 失效原因
        @return : 融合状态字典
        """

        self.valid = False

        self.fault = reason

        self.mode = "invalid"

        self.stationary = False

        self.stationary_duration_s = 0.0

        self.linear_mps = None

        self.angular_radps = None

        self.dt = None

        self.gain = 0.0

        self.innovation = None

        return self.snapshot()


    # =================================================
    # 3.3 IMU 数据检查
    # =================================================

    @staticmethod
    def read_imu(imu):
        """
        @description : 提取有效 IMU 连续航向及采样计数
        @param imu : IMU 状态字典
        @return : 航向角和采样计数，无效时返回 None
        """

        if (
            not isinstance(imu, dict)
            or imu.get("valid") is not True
        ):

            return None

        yaw = imu.get(
            "continuous_yaw_rad"
        )

        age = imu.get(
            "age_ms"
        )

        count = imu.get(
            "sample_count"
        )

        if (
            not finite(yaw)
            or not finite(age)
            or not 0 <= age <= 50
            or type(count) is not int
            or count < 0
        ):

            return None

        return yaw, count


    # =================================================
    # 3.4 融合更新
    # =================================================


    def update_stationary(
        self,
        dr,
        dl,
        total_delta,
        imu,
        imu_delta,
        dt
    ):
        """
        @description : 更新机器人静止检测状态
        @param dr : 右轮位移增量，单位 m
        @param dl : 左轮位移增量，单位 m
        @param total_delta : 累计路程增量，单位 m
        @param imu : IMU 状态字典
        @param imu_delta : 有效 IMU 旋转增量
        @param dt : 采样周期，单位 s
        @return : true 表示已确认静止
        """

        gyro_z = (

            imu.get("yaw_rate_radps")

            if isinstance(imu, dict)

            else None

        )

        # 双轮编码器均未发生有效运动

        wheels_stationary = (

            abs(dr) <= STATIONARY_WHEEL_EPS_M

            and abs(dl) <= STATIONARY_WHEEL_EPS_M

            and abs(total_delta) <=
                STATIONARY_WHEEL_EPS_M

        )

        # IMU 瞬时及区间平均角速度均接近零

        imu_stationary = (

            finite(gyro_z)

            and finite(imu_delta)

            and abs(gyro_z) <=
                STATIONARY_GYRO_RADPS

            and abs(imu_delta / dt) <=
                STATIONARY_GYRO_RADPS

        )

        if wheels_stationary and imu_stationary:

            self.stationary_duration_s += dt

            self.stationary = (

                self.stationary_duration_s + 1e-9
                >= STATIONARY_DWELL_S

            )

        else:

            # 检测到运动或 IMU 异常立即解除约束

            self.stationary_duration_s = 0.0

            self.stationary = False

        return self.stationary


    def update(
        self,
        odom,
        imu,
        timestamp_s
    ):
        """
        @description : 输入同一底盘快照及单调时钟秒数
        @param odom : 轮式里程计字典
        @param imu : IMU 状态字典
        @param timestamp_s : Linux monotonic 采样接收时间
        @return : 融合状态字典
        """

        # ---------------------------------------------
        # 1. 检查运行状态与时间戳
        # ---------------------------------------------

        if self.fault is not None:

            return self.snapshot()

        if not finite(timestamp_s):

            return self.invalidate(
                "invalid_timestamp"
            )

        if (
            self.previous is not None
            and timestamp_s <= self.previous[0]
        ):

            # 不重复消费同一时间或乱序数据

            return self.snapshot()


        # ---------------------------------------------
        # 2. 检查轮式里程计数据
        # ---------------------------------------------

        keys = (
            "x_m",
            "y_m",
            "yaw_rad",
            "right_distance_m",
            "left_distance_m",
            "total_distance_m"
        )

        if (
            not isinstance(odom, dict)
            or odom.get("valid") is not True
            or not all(
                finite(odom.get(k))
                for k in keys
            )
        ):

            return self.invalidate(
                "wheel_odom_invalid"
            )

        (
            x,
            y,
            yaw,
            right,
            left,
            total

        ) = (
            odom[k]
            for k in keys
        )

        if (
            total < 0
            or abs(yaw) > math.pi + 1e-6
        ):

            return self.invalidate(
                "wheel_odom_range"
            )


        # ---------------------------------------------
        # 3. 获取当前传感器快照
        # ---------------------------------------------

        current_imu = self.read_imu(
            imu
        )

        current = (
            timestamp_s,
            right,
            left,
            total
        )


        # ---------------------------------------------
        # 4. 首次采样建立基准
        # ---------------------------------------------

        if self.previous is None:

            self.pose = [
                x,
                y,
                wrap(yaw)
            ]

            self.previous = current

            self.previous_imu = current_imu

            self.valid = True

            self.mode = "baseline"

            return self.snapshot()


        # ---------------------------------------------
        # 5. 计算采样周期
        # ---------------------------------------------

        (
            t0,
            r0,
            l0,
            total0

        ) = self.previous

        dt = timestamp_s - t0

        if dt > MAX_GAP_S:

            return self.invalidate(
                "telemetry_gap"
            )


        # ---------------------------------------------
        # 6. 计算左右轮运动增量
        # ---------------------------------------------

        dr = right - r0

        dl = left - l0

        # 车体中心移动距离

        ds = (dr + dl) / 2.0

        # 轮式旋转增量

        dw = (
            dr - dl
        ) / WHEEL_BASE_M


        # ---------------------------------------------
        # 7. 检查累计距离连续性
        # ---------------------------------------------

        # 允许 MCU float 累计里程的微小舍入误差

        tolerance = max(

            0.0005,

            2e-6 * max(
                abs(right),
                abs(left),
                abs(r0),
                abs(l0),
                total,
                total0
            )

        )

        if (
            total < total0 - tolerance
            or abs(ds) > total - total0 + tolerance
        ):

            return self.invalidate(
                "wheel_odom_discontinuity"
            )

        # 检查编码器累计位移异常跳变

        if max(
            abs(dr),
            abs(dl)
        ) > 1.0 * dt + 0.05:

            return self.invalidate(
                "wheel_delta_outlier"
            )


        # ---------------------------------------------
        # 8. 计算过程噪声与观测噪声
        # ---------------------------------------------

        # 位移过程噪声方差

        qs = (
            DISTANCE_NOISE ** 2 * dt
            +
            (
                DISTANCE_SCALE * abs(ds)
            ) ** 2
        )

        # 轮式旋转增量方差

        qw = (
            WHEEL_YAW_NOISE ** 2 * dt
            +
            (
                WHEEL_YAW_SCALE * abs(dw)
            ) ** 2
        )

        # IMU 旋转增量观测方差

        ri = (
            IMU_YAW_NOISE ** 2 * dt
        )


        # ---------------------------------------------
        # 9. 默认使用轮式旋转增量
        # ---------------------------------------------

        angle = dw

        qa = qw

        gain = 0.0

        innovation = None

        mode = "wheel_only"


        # ---------------------------------------------
        # 10. 卡尔曼航向增量更新
        # ---------------------------------------------

        if (
            current_imu is not None
            and self.previous_imu is not None
            and current_imu[1] >
                self.previous_imu[1]
        ):

            # IMU 连续航向增量

            di = (
                current_imu[0] -
                self.previous_imu[0]
            )

            # 观测残差

            innovation = di - dw

            # 异常观测门限

            threshold = max(

                0.15,

                5 * math.sqrt(
                    qw + ri
                )

            )

            if abs(innovation) <= threshold:

                # 卡尔曼增益

                gain = qw / (
                    qw + ri
                )

                # 融合后的旋转增量

                angle = (
                    dw +
                    gain * innovation
                )

                # Joseph 形式的标量协方差更新

                qa = (
                    (1 - gain) ** 2 * qw
                    +
                    gain ** 2 * ri
                )

                mode = "fused"

            else:

                mode = "imu_rejected"


        # ---------------------------------------------
        # 11. IMU 重复采样处理
        # ---------------------------------------------

        # 重复采样时清除 IMU 增量基准
        # 下一次有效采样重新建立基准

        if (
            current_imu is not None
            and self.previous_imu is not None
            and current_imu[1] ==
                self.previous_imu[1]
        ):

            current_imu = None


        # ---------------------------------------------
        # 12. SE(2) 圆弧积分与静止约束
        # ---------------------------------------------

        # 只有正常且新鲜的 IMU 增量才允许参与静止判断

        stationary_imu_delta = (

            di if mode == "fused" else None

        )

        if self.update_stationary(

            dr,

            dl,

            total - total0,

            imu,

            stationary_imu_delta,

            dt

        ):

            # 保持当前位姿，不继续积分陀螺仪残余漂移

            ds = 0.0

            angle = 0.0

            gain = 0.0

            mode = "stationary"

            # 保留少量过程噪声，不强制清零协方差

            qs = STATIONARY_DISTANCE_NOISE ** 2 * dt

            qa = STATIONARY_YAW_NOISE ** 2 * dt

        x, y, yaw = self.pose

        sinc, derivative = arc_terms(
            angle
        )

        mid = yaw + angle / 2.0

        c = math.cos(mid)

        s = math.sin(mid)

        dx = ds * sinc * c

        dy = ds * sinc * s

        self.pose = [

            x + dx,

            y + dy,

            wrap(yaw + angle)

        ]


        # ---------------------------------------------
        # 13. EKF 状态雅可比矩阵
        # ---------------------------------------------

        # F = ∂f / ∂x

        F = [

            [1.0, 0.0, -dy],

            [0.0, 1.0, dx],

            [0.0, 0.0, 1.0]

        ]


        # ---------------------------------------------
        # 14. 运动噪声雅可比矩阵
        # ---------------------------------------------

        # G = ∂f / ∂u

        G = [

            [
                sinc * c,

                ds * (
                    derivative * c -
                    0.5 * sinc * s
                )
            ],

            [
                sinc * s,

                ds * (
                    derivative * s +
                    0.5 * sinc * c
                )
            ],

            [0.0, 1.0]

        ]


        # ---------------------------------------------
        # 15. EKF 协方差传播
        # ---------------------------------------------

        # P = F P F^T + G Q G^T

        prior = matmul(

            matmul(F, self.P),

            transpose(F)

        )

        Q = [

            [qs, 0.0],

            [0.0, qa]

        ]

        noise = matmul(

            matmul(G, Q),

            transpose(G)

        )

        combined = [

            [
                prior[i][j] + noise[i][j]

                for j in range(3)
            ]

            for i in range(3)

        ]

        # 保持协方差矩阵对称

        self.P = [

            [
                0.5 * (
                    combined[i][j] +
                    combined[j][i]
                )

                for j in range(3)
            ]

            for i in range(3)

        ]


        # ---------------------------------------------
        # 16. 保存本次采样状态
        # ---------------------------------------------

        self.previous = current

        self.previous_imu = current_imu

        self.valid = True

        self.mode = mode

        self.linear_mps = ds / dt

        self.angular_radps = angle / dt

        self.dt = dt

        self.gain = gain

        self.innovation = innovation

        self.sample_count += 1

        return self.snapshot()


    # =================================================
    # 3.5 融合状态快照
    # =================================================

    def snapshot(self):
        """
        @description : 返回融合状态，不修改内部状态
        @return : 可序列化的融合里程计字典
        """

        x, y, yaw = self.pose

        return {

            "valid": self.valid,

            "mode": self.mode,

            "error": self.fault,

            "source": "wheel_imu_incremental_ekf",

            "frame_id": "odom",

            "child_frame_id": "base_footprint",

            # -----------------------------------------
            # 位姿
            # -----------------------------------------

            "x_m": (
                x if self.valid else None
            ),

            "y_m": (
                y if self.valid else None
            ),

            "yaw_rad": (
                yaw if self.valid else None
            ),

            "yaw_deg": (
                math.degrees(yaw)
                if self.valid else None
            ),

            # -----------------------------------------
            # 运动速度
            # -----------------------------------------

            "linear_mps": self.linear_mps,

            "angular_radps": self.angular_radps,

            "velocity_valid": (
                self.valid
                and self.dt is not None
            ),

            # -----------------------------------------
            # 采样信息
            # -----------------------------------------

            "sample_interval_ms": (
                self.dt * 1000
                if self.dt is not None
                else None
            ),

            "sample_count": self.sample_count,

            # -----------------------------------------
            # 融合状态
            # -----------------------------------------

            "stationary": self.stationary,

            "stationary_duration_ms": (

                self.stationary_duration_s * 1000

            ),

            "imu_used": (
                self.mode == "fused"
            ),

            "kalman_gain": self.gain,

            "innovation_rad": self.innovation,

            # -----------------------------------------
            # 位姿协方差矩阵
            # -----------------------------------------

            "pose_covariance": (

                [
                    row[:]
                    for row in self.P
                ]

                if self.valid else None

            )

        }
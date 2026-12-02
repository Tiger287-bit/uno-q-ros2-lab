"""
@description : 轮式里程计与 IMU 融合 EKF 单元测试
"""

import math
import unittest

from services.wheel_imu_ekf import (
    WheelImuEKF,
    WHEEL_BASE_M
)


# =====================================================
# 1. 模拟传感器数据
# =====================================================

def wheel(
    r=0,
    l=0,
    total=0,
    x=0,
    y=0,
    yaw=0
):

    return {

        "valid": True,

        "x_m": x,

        "y_m": y,

        "yaw_rad": yaw,

        "right_distance_m": r,

        "left_distance_m": l,

        "total_distance_m": total

    }


def imu(
    yaw=0,
    count=0
):

    return {

        "valid": True,

        "continuous_yaw_rad": yaw,

        "sample_count": count,

        "age_ms": 5

    }


# =====================================================
# 2. EKF 单元测试
# =====================================================

class TestWheelImuEKF(unittest.TestCase):


    def setUp(self):

        self.ekf = WheelImuEKF()

        self.ekf.update(
            wheel(),
            imu(),
            0.0
        )


    # =================================================
    # 1. 初始位姿建立
    # =================================================

    def test_baseline(self):

        s = self.ekf.snapshot()

        self.assertTrue(
            s["valid"]
        )

        self.assertFalse(
            s["velocity_valid"]
        )


    # =================================================
    # 2. 静止测试
    # =================================================

    def test_stationary(self):

        s = self.ekf.update(
            wheel(),
            imu(0, 10),
            0.1
        )

        self.assertEqual(
            s["mode"],
            "fused"
        )

        self.assertAlmostEqual(
            s["x_m"],
            0
        )

        self.assertAlmostEqual(
            s["yaw_rad"],
            0
        )


    # =================================================
    # 3. 正向与反向直行
    # =================================================

    def test_forward_and_reverse(self):

        s = self.ekf.update(

            wheel(
                0.02,
                0.02,
                0.02
            ),

            imu(0, 10),

            0.1

        )

        self.assertAlmostEqual(
            s["x_m"],
            0.02
        )

        s = self.ekf.update(

            wheel(
                0,
                0,
                0.04
            ),

            imu(0, 20),

            0.2

        )

        self.assertAlmostEqual(
            s["x_m"],
            0
        )

        self.assertAlmostEqual(
            s["linear_mps"],
            -0.2
        )


    # =================================================
    # 4. 原地旋转
    # =================================================

    def test_rotation(self):

        d = (
            0.1 *
            WHEEL_BASE_M /
            2
        )

        s = self.ekf.update(

            wheel(d, -d),

            imu(0.1, 10),

            0.1

        )

        self.assertAlmostEqual(
            s["yaw_rad"],
            0.1
        )

        self.assertAlmostEqual(
            s["x_m"],
            0
        )


    # =================================================
    # 5. 圆弧运动
    # =================================================

    def test_arc(self):

        a = (
            0.02 /
            WHEEL_BASE_M
        )

        s = self.ekf.update(

            wheel(
                0.03,
                0.01,
                0.02
            ),

            imu(a, 10),

            0.1

        )

        self.assertAlmostEqual(

            s["x_m"],

            WHEEL_BASE_M *
            math.sin(a)

        )

        self.assertAlmostEqual(

            s["y_m"],

            WHEEL_BASE_M *
            (1 - math.cos(a))

        )


    # =================================================
    # 6. 双传感器融合
    # =================================================

    def test_fusion(self):

        d = (
            0.1 *
            WHEEL_BASE_M /
            2
        )

        s = self.ekf.update(

            wheel(d, -d),

            imu(0.06, 10),

            0.1

        )

        self.assertTrue(

            0.06 < s["yaw_rad"] < 0.1

        )

        self.assertTrue(

            0 < s["kalman_gain"] < 1

        )


    # =================================================
    # 7. IMU 失效与恢复
    # =================================================

    def test_imu_fallback_and_recovery(self):

        s = self.ekf.update(

            wheel(
                0.01,
                0.01,
                0.01
            ),

            None,

            0.1

        )

        self.assertEqual(
            s["mode"],
            "wheel_only"
        )

        # IMU 恢复后首先建立基准

        s = self.ekf.update(

            wheel(
                0.02,
                0.02,
                0.02
            ),

            imu(0.5, 20),

            0.2

        )

        self.assertEqual(
            s["mode"],
            "wheel_only"
        )

        # 下一次采样恢复融合

        s = self.ekf.update(

            wheel(
                0.03,
                0.03,
                0.03
            ),

            imu(0.5, 30),

            0.3

        )

        self.assertEqual(
            s["mode"],
            "fused"
        )

        self.assertAlmostEqual(
            s["yaw_rad"],
            0
        )


    # =================================================
    # 8. IMU 重复采样
    # =================================================

    def test_duplicate_imu(self):

        s = self.ekf.update(

            wheel(),

            imu(),

            0.1

        )

        self.assertEqual(
            s["mode"],
            "wheel_only"
        )

        s = self.ekf.update(

            wheel(),

            imu(0.1, 20),

            0.2

        )

        self.assertEqual(
            s["mode"],
            "wheel_only"
        )

        self.assertAlmostEqual(
            s["yaw_rad"],
            0
        )


    # =================================================
    # 9. 异常观测拒绝
    # =================================================

    def test_outlier(self):

        s = self.ekf.update(

            wheel(),

            imu(2, 10),

            0.1

        )

        self.assertEqual(
            s["mode"],
            "imu_rejected"
        )

        self.assertAlmostEqual(
            s["yaw_rad"],
            0
        )


    # =================================================
    # 10. 航向角回绕
    # =================================================

    def test_wrap(self):

        self.ekf.reset()

        self.ekf.update(

            wheel(yaw=3.1),

            imu(3.1, 0),

            0

        )

        d = (
            0.1 *
            WHEEL_BASE_M /
            2
        )

        s = self.ekf.update(

            wheel(d, -d),

            imu(3.2, 10),

            0.1

        )

        self.assertAlmostEqual(

            s["yaw_rad"],

            3.2 - 2 * math.pi

        )


    # =================================================
    # 11. 通信超时及重置恢复
    # =================================================

    def test_gap_reset(self):

        s = self.ekf.update(

            wheel(),

            imu(),

            0.6

        )

        self.assertFalse(
            s["valid"]
        )

        self.assertFalse(

            self.ekf.update(

                wheel(),

                imu(),

                0.7

            )["valid"]

        )

        self.ekf.reset()

        self.assertTrue(

            self.ekf.update(

                wheel(),

                imu(),

                0.8

            )["valid"]

        )


    # =================================================
    # 12. 轮式里程计异常复位
    # =================================================

    def test_wheel_reset(self):

        self.ekf.update(

            wheel(
                0.02,
                0.02,
                0.02
            ),

            imu(0, 10),

            0.1

        )

        s = self.ekf.update(

            wheel(),

            imu(0, 20),

            0.2

        )

        self.assertEqual(

            s["error"],

            "wheel_odom_discontinuity"

        )


    # =================================================
    # 13. 重复时间戳
    # =================================================

    def test_duplicate_timestamp(self):

        a = self.ekf.update(

            wheel(
                0.01,
                0.01,
                0.01
            ),

            imu(0, 10),

            0.1

        )

        b = self.ekf.update(

            wheel(
                0.01,
                0.01,
                0.01
            ),

            imu(0, 10),

            0.1

        )

        self.assertEqual(
            a,
            b
        )


    # =================================================
    # 14. MCU 浮点舍入误差
    # =================================================

    def test_float_rounding(self):

        self.ekf.reset()

        self.ekf.update(

            wheel(10, 10, 10),

            imu(),

            0

        )

        s = self.ekf.update(

            wheel(
                10.01002,
                10.01002,
                10.01
            ),

            imu(0, 10),

            0.1

        )

        self.assertTrue(
            s["valid"]
        )


    # =================================================
    # 15. 协方差矩阵检查
    # =================================================

    def test_covariance(self):

        for k in range(1, 101):

            s = self.ekf.update(

                wheel(

                    k * 0.002,

                    k * 0.001,

                    k * 0.0015

                ),

                imu(

                    k * 0.001 /
                    WHEEL_BASE_M,

                    k * 10

                ),

                k * 0.1

            )

        P = s["pose_covariance"]

        # 检查对角元素和矩阵对称性

        for i in range(3):

            self.assertGreater(
                P[i][i],
                0
            )

            for j in range(3):

                self.assertAlmostEqual(
                    P[i][j],
                    P[j][i]
                )

        # 检查二阶顺序主子式

        self.assertGreater(

            P[0][0] * P[1][1]
            -
            P[0][1] ** 2,

            0

        )

        # 检查协方差矩阵行列式

        det = sum(

            P[0][i] *

            (

                P[1][(i + 1) % 3] *
                P[2][(i + 2) % 3]

                -

                P[1][(i + 2) % 3] *
                P[2][(i + 1) % 3]

            )

            for i in range(3)

        )

        self.assertGreater(
            det,
            0
        )


# =====================================================
# 3. 测试入口
# =====================================================

if __name__ == "__main__":

    unittest.main()
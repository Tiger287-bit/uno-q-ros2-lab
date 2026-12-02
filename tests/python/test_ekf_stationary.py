"""
@description : EKF 静止检测与航向漂移抑制测试
"""

import unittest

from services.wheel_imu_ekf import (
    WheelImuEKF,
    WHEEL_BASE_M
)


# =====================================================
# 1. 模拟传感器数据
# =====================================================

def wheel(
    right=0.0,
    left=0.0,
    total=0.0,
    yaw=0.0
):

    return {

        "valid": True,

        "x_m": 0.0,

        "y_m": 0.0,

        "yaw_rad": yaw,

        "right_distance_m": right,

        "left_distance_m": left,

        "total_distance_m": total

    }


def imu(
    yaw=0.0,
    count=0,
    gyro_z=0.001
):

    return {

        "valid": True,

        "continuous_yaw_rad": yaw,

        "sample_count": count,

        "age_ms": 5,

        "yaw_rate_radps": gyro_z

    }


# =====================================================
# 2. 静止约束测试
# =====================================================

class TestEKFStationary(unittest.TestCase):

    def setUp(self):

        self.ekf = WheelImuEKF()

        self.ekf.update(

            wheel(),

            imu(),

            0.0

        )


    def enter_stationary(self):
        """
        @description : 模拟连续 1 秒静止状态
        @return : EKF 状态
        """

        for k in range(1, 11):

            result = self.ekf.update(

                wheel(),

                imu(k * 0.0001, k * 10),

                k * 0.1

            )

        self.assertTrue(result["stationary"])

        self.assertEqual(result["mode"], "stationary")

        return result


    # =================================================
    # 1. 静止确认时间
    # =================================================

    def test_stationary_dwell(self):

        for k in range(1, 5):

            result = self.ekf.update(

                wheel(),

                imu(k * 0.0001, k * 10),

                k * 0.1

            )

            self.assertFalse(result["stationary"])

        result = self.ekf.update(

            wheel(),

            imu(0.0005, 50),

            0.5

        )

        self.assertTrue(result["stationary"])

        self.assertEqual(result["mode"], "stationary")


    # =================================================
    # 2. 长时间静止航向漂移抑制
    # =================================================

    def test_long_stationary_drift(self):

        initial = self.enter_stationary()

        initial_yaw = initial["yaw_rad"]

        for k in range(11, 601):

            result = self.ekf.update(

                wheel(),

                imu(k * 0.0001, k * 10),

                k * 0.1

            )

        self.assertTrue(result["valid"])

        self.assertTrue(result["stationary"])

        self.assertAlmostEqual(

            result["yaw_rad"],

            initial_yaw,

            places=10

        )

        self.assertAlmostEqual(result["x_m"], 0.0)

        self.assertAlmostEqual(result["y_m"], 0.0)

        self.assertEqual(result["linear_mps"], 0.0)

        self.assertEqual(result["angular_radps"], 0.0)

        self.assertFalse(result["imu_used"])


    # =================================================
    # 3. 静止时不将航向强制归零
    # =================================================

    def test_preserve_heading(self):

        self.ekf.reset()

        self.ekf.update(

            wheel(yaw=1.0),

            imu(),

            0.0

        )

        result = self.enter_stationary()

        self.assertAlmostEqual(

            result["yaw_rad"],

            1.0,

            places=3

        )


    # =================================================
    # 4. 恢复直行时立即解除静止约束
    # =================================================

    def test_resume_motion(self):

        initial = self.enter_stationary()

        result = self.ekf.update(

            wheel(

                right=0.02,

                left=0.02,

                total=0.02

            ),

            imu(0.001, 110),

            1.1

        )

        self.assertFalse(result["stationary"])

        self.assertEqual(result["mode"], "fused")

        self.assertGreater(result["x_m"], 0.019)

        self.assertAlmostEqual(

            result["linear_mps"],

            0.2

        )

        # 确保静止期间的 IMU 增量不会再次积分

        self.assertAlmostEqual(

            result["yaw_rad"],

            initial["yaw_rad"],

            places=10

        )


    # =================================================
    # 5. 原地旋转不能误判为静止
    # =================================================

    def test_in_place_rotation(self):

        initial = self.enter_stationary()

        angle = 0.1

        distance = angle * WHEEL_BASE_M / 2

        result = self.ekf.update(

            wheel(

                right=distance,

                left=-distance

            ),

            imu(

                yaw=0.101,

                count=110,

                gyro_z=1.0

            ),

            1.1

        )

        self.assertFalse(result["stationary"])

        self.assertEqual(result["mode"], "fused")

        self.assertAlmostEqual(result["linear_mps"], 0)

        self.assertAlmostEqual(

            result["yaw_rad"],

            initial["yaw_rad"] + angle

        )


    # =================================================
    # 6. 外部旋转时解除静止约束
    # =================================================

    def test_external_rotation(self):

        initial = self.enter_stationary()

        result = self.ekf.update(

            wheel(),

            imu(

                yaw=0.051,

                count=110,

                gyro_z=0.5

            ),

            1.1

        )

        self.assertFalse(result["stationary"])

        self.assertEqual(result["mode"], "fused")

        self.assertGreater(

            result["yaw_rad"],

            initial["yaw_rad"]

        )


    # =================================================
    # 7. IMU 失效时解除静止约束
    # =================================================

    def test_invalid_imu(self):

        self.enter_stationary()

        result = self.ekf.update(

            wheel(),

            None,

            1.1

        )

        self.assertTrue(result["valid"])

        self.assertFalse(result["stationary"])

        self.assertEqual(result["mode"], "wheel_only")


    # =================================================
    # 8. IMU 重复采样保护
    # =================================================

    def test_duplicate_imu(self):

        self.enter_stationary()

        result = self.ekf.update(

            wheel(),

            imu(0.001, 100),

            1.1

        )

        self.assertFalse(result["stationary"])

        self.assertEqual(result["mode"], "wheel_only")


    # =================================================
    # 9. 防止短时间往返运动被误判为静止
    # =================================================

    def test_round_trip_motion(self):

        self.enter_stationary()

        result = self.ekf.update(

            wheel(total=0.005),

            imu(0.0011, 110),

            1.1

        )

        self.assertFalse(result["stationary"])


    # =================================================
    # 10. 静止状态协方差连续性
    # =================================================

    def test_stationary_covariance(self):

        initial = self.enter_stationary()

        covariance = initial["pose_covariance"]

        result = self.ekf.update(

            wheel(),

            imu(0.0011, 110),

            1.1

        )

        current = result["pose_covariance"]

        for i in range(3):

            self.assertGreaterEqual(

                current[i][i],

                covariance[i][i]

            )

            for j in range(3):

                self.assertAlmostEqual(

                    current[i][j],

                    current[j][i]

                )


if __name__ == "__main__":

    unittest.main()
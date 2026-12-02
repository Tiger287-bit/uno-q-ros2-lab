"""
@description : 里程计原点管理单元测试
"""

import math
import unittest

from services.odom_origin import OdomOrigin


def wheel(
    x=0.0,
    y=0.0,
    yaw=0.0,
    total=0.0
):

    return {
        "valid": True,
        "x_m": x,
        "y_m": y,
        "yaw_rad": yaw,
        "linear_mps": 0.0,
        "angular_radps": 0.0,
        "right_distance_m": total,
        "left_distance_m": total,
        "total_distance_m": total
    }


class TestOdomOrigin(unittest.TestCase):

    def setUp(self):

        self.origin = OdomOrigin()


    # 1. 初始坐标系

    def test_initial_origin(self):

        result = self.origin.transform(

            wheel(1.0, 2.0, 0.5, 3.0)

        )

        self.assertAlmostEqual(result["x_m"], 1.0)

        self.assertAlmostEqual(result["y_m"], 2.0)

        self.assertAlmostEqual(result["yaw_rad"], 0.5)

        self.assertEqual(result["origin_id"], 0)


    # 2. 重置后位姿归零

    def test_reset(self):

        raw = wheel(

            1.0,

            2.0,

            math.pi / 2,

            3.0

        )

        self.origin.reset(raw)

        result = self.origin.transform(raw)

        self.assertAlmostEqual(result["x_m"], 0.0)

        self.assertAlmostEqual(result["y_m"], 0.0)

        self.assertAlmostEqual(result["yaw_rad"], 0.0)

        self.assertEqual(result["origin_id"], 1)


    # 3. 旋转后的坐标系正确转换

    def test_rotated_frame(self):

        self.origin.reset(

            wheel(
                1.0,
                2.0,
                math.pi / 2,
                3.0
            )

        )

        result = self.origin.transform(

            wheel(
                1.0,
                3.0,
                math.pi / 2,
                4.0
            )

        )

        self.assertAlmostEqual(result["x_m"], 1.0)

        self.assertAlmostEqual(result["y_m"], 0.0)

        self.assertAlmostEqual(result["yaw_rad"], 0.0)


    # 4. 累计路程保持连续

    def test_distance_preserved(self):

        raw = wheel(total=5.0)

        self.origin.reset(raw)

        result = self.origin.transform(raw)

        self.assertEqual(
            result["total_distance_m"],
            5.0
        )

        self.assertEqual(
            result["right_distance_m"],
            5.0
        )

        self.assertEqual(
            result["left_distance_m"],
            5.0
        )


    # 5. 多次重置

    def test_multiple_resets(self):

        self.origin.reset(wheel())

        self.origin.reset(wheel(1, 1, 1, 2))

        result = self.origin.transform(

            wheel(1, 1, 1, 2)

        )

        self.assertEqual(result["origin_id"], 2)

        self.assertAlmostEqual(result["x_m"], 0)

        self.assertAlmostEqual(result["y_m"], 0)

        self.assertAlmostEqual(result["yaw_rad"], 0)


    # 6. 无效数据拒绝

    def test_invalid_reset(self):

        with self.assertRaises(ValueError):

            self.origin.reset({
                "valid": False
            })


    # 7. MCU 累计里程复位检测

    def test_discontinuity(self):

        self.origin.transform(
            wheel(total=5.0)
        )

        result = self.origin.transform(
            wheel(total=0.0)
        )

        self.assertFalse(result["valid"])

        self.assertEqual(

            result["error"],

            "raw_odom_discontinuity"

        )

        # 显式重置后允许重新建立原点

        self.origin.reset(wheel())

        result = self.origin.transform(wheel())

        self.assertTrue(result["valid"])


    # 8. 原点变换不影响原始数据

    def test_raw_data_preserved(self):

        raw = wheel(1, 2, 0.5, 3)

        self.origin.reset(raw)

        self.origin.transform(raw)

        self.assertEqual(raw["x_m"], 1)

        self.assertEqual(raw["y_m"], 2)

        self.assertEqual(raw["yaw_rad"], 0.5)


if __name__ == "__main__":

    unittest.main()
    
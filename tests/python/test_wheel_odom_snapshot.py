import unittest

from services.wheel_odom_snapshot import (
    parse_wheel_odom_snapshot
)

from services.mcu_service import MCUService


class TestWheelOdomSnapshot(unittest.TestCase):

    def setUp(self):

        self.parts = [
            "1", "0.2", "0.01", "0.1",
            "0.15", "0.02",
            "0.21", "0.19", "0.2", "10.1"
        ]

    def test_valid_snapshot(self):

        result = parse_wheel_odom_snapshot(
            self.parts
        )

        self.assertTrue(result["valid"])

        self.assertAlmostEqual(
            result["x_m"], 0.2
        )

        self.assertAlmostEqual(
            result["linear_mps"], 0.15
        )

    def test_invalid_state(self):

        self.parts[0] = "0"

        result = parse_wheel_odom_snapshot(
            self.parts
        )

        self.assertFalse(result["valid"])

        self.assertIsNone(result["x_m"])

    def test_initial_baseline(self):

        self.parts[-1] = "0"

        result = parse_wheel_odom_snapshot(
            self.parts
        )

        self.assertTrue(result["valid"])

        self.assertFalse(
            result["velocity_valid"]
        )

        self.assertIsNone(
            result["linear_mps"]
        )

    def test_invalid_length(self):

        with self.assertRaises(ValueError):

            parse_wheel_odom_snapshot(
                self.parts[:-1]
            )

    def test_invalid_flag(self):

        self.parts[0] = "2"

        with self.assertRaises(ValueError):

            parse_wheel_odom_snapshot(
                self.parts
            )

    def test_nonfinite_value(self):

        self.parts[1] = "nan"

        with self.assertRaises(ValueError):

            parse_wheel_odom_snapshot(
                self.parts
            )

    def test_invalid_interval(self):

        self.parts[-1] = "60"

        with self.assertRaises(ValueError):

            parse_wheel_odom_snapshot(
                self.parts
            )

    def make_chassis_parts(self):

        chassis = ["0"] * 16

        imu = ["0"] * 15

        heading = (
            ["0"] * 8
            + ["1.0", "0.0", "0.8"]
        )

        return chassis + imu + heading + self.parts

    def test_rpc_v10_snapshot(self):

        service = MCUService.__new__(
            MCUService
        )

        parts = self.make_chassis_parts()

        self.assertEqual(len(parts), 52)

        result = service._parse_chassis_snapshot(
            ",".join(parts)
        )

        self.assertTrue(
            result["odom"]["valid"]
        )

        self.assertAlmostEqual(
            result["heading"]["kd"], 0.8
        )

    def test_odometry_error_isolation(self):

        service = MCUService.__new__(
            MCUService
        )

        self.parts[1] = "nan"

        result = service._parse_chassis_snapshot(
            ",".join(self.make_chassis_parts())
        )

        self.assertFalse(
            result["odom"]["valid"]
        )

        self.assertEqual(
            result["control_mode"], "none"
        )

    def test_reject_old_rpc_snapshot(self):

        service = MCUService.__new__(
            MCUService
        )

        parts = self.make_chassis_parts()[:42]

        with self.assertRaises(ValueError):

            service._parse_chassis_snapshot(
                ",".join(parts)
            )


if __name__ == "__main__":

    unittest.main()

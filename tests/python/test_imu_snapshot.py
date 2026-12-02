import unittest

from services.imu_snapshot import (
    parse_imu_snapshot,
    IMU_SNAPSHOT_FIELDS
)


def make_snapshot():

    # Original 15 fields + six-axis extension.
    return [
        "1", "106", "1", "1", "1",
        "300", "1000", "0", "5",
        "0.1", "0.1", "0.02", "0.001",
        "10", "500",
        "0.1", "-0.2", "9.81",
        "0.01", "-0.01", "0.02"
    ]


class TestImuSnapshot(unittest.TestCase):

    def test_valid_six_axis(self):

        fields = make_snapshot()

        self.assertEqual(
            len(fields), IMU_SNAPSHOT_FIELDS
        )

        result = parse_imu_snapshot(fields)

        self.assertTrue(result["valid"])
        self.assertTrue(result["six_axis_valid"])

        self.assertEqual(
            result["linear_acceleration_mps2"]["z"],
            9.81
        )

        self.assertEqual(
            result["angular_velocity_radps"]["z"],
            0.02
        )

    def test_stale_sample(self):

        fields = make_snapshot()
        fields[8] = "51"

        result = parse_imu_snapshot(fields)

        self.assertFalse(result["valid"])
        self.assertFalse(result["six_axis_valid"])

        self.assertIsNone(
            result["linear_acceleration_mps2"]
        )

    def test_uncalibrated(self):

        fields = make_snapshot()
        fields[3] = "0"

        result = parse_imu_snapshot(fields)

        self.assertFalse(result["six_axis_valid"])

    def test_nonfinite_extension(self):

        fields = make_snapshot()
        fields[15] = "nan"

        result = parse_imu_snapshot(fields)

        self.assertTrue(result["valid"])
        self.assertFalse(result["six_axis_valid"])

    def test_old_protocol(self):

        with self.assertRaises(ValueError):
            parse_imu_snapshot(make_snapshot()[:15])


if __name__ == "__main__":
    unittest.main()

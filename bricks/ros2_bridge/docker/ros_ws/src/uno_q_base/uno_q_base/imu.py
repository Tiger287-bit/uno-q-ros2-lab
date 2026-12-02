"""
Convert the measured six-axis IMU snapshot to sensor_msgs/Imu.

No full orientation estimate is available.
The sensor timestamp is approximated using snapshot time and age.
"""

import math

from rclpy.time import Time
from sensor_msgs.msg import Imu


MAX_SAMPLE_AGE_MS = 50


def finite(value):

    return (
        type(value) in (int, float)
        and math.isfinite(value)
    )


def valid_vector(vector):

    return (
        isinstance(vector, dict)
        and all(
            finite(vector.get(axis))
            for axis in ("x", "y", "z")
        )
    )


def create_imu_message(imu, stamp_ns, frame_id="imu_link"):

    if not isinstance(imu, dict):
        return None

    if (
        imu.get("valid") is not True
        or imu.get("six_axis_valid") is not True
    ):
        return None

    age_ms = imu.get("age_ms")
    sample_count = imu.get("sample_count")

    if not (
        type(age_ms) is int
        and 0 <= age_ms <= MAX_SAMPLE_AGE_MS
        and type(sample_count) is int
        and 0 <= sample_count <= 0xFFFFFFFF
        and type(stamp_ns) is int
        and stamp_ns > 0
        and isinstance(frame_id, str)
        and frame_id
    ):
        return None

    accel = imu.get("linear_acceleration_mps2")
    gyro = imu.get("angular_velocity_radps")

    if not (
        valid_vector(accel)
        and valid_vector(gyro)
    ):
        return None

    # Approximate sampling time.
    # This is not MCU/Linux clock synchronization.
    sample_stamp_ns = stamp_ns - age_ms * 1000000

    if sample_stamp_ns <= 0:
        return None

    msg = Imu()

    msg.header.stamp = Time(
        nanoseconds=sample_stamp_ns
    ).to_msg()

    msg.header.frame_id = frame_id

    msg.linear_acceleration.x = float(accel["x"])
    msg.linear_acceleration.y = float(accel["y"])
    msg.linear_acceleration.z = float(accel["z"])

    msg.angular_velocity.x = float(gyro["x"])
    msg.angular_velocity.y = float(gyro["y"])
    msg.angular_velocity.z = float(gyro["z"])

    # Orientation unavailable.
    msg.orientation.w = 1.0

    msg.orientation_covariance = [
        -1.0, 0.0, 0.0,
         0.0, 0.0, 0.0,
         0.0, 0.0, 0.0
    ]

    # Measurement covariance has not been characterized.
    msg.angular_velocity_covariance = [0.0] * 9
    msg.linear_acceleration_covariance = [0.0] * 9

    return msg

import math

import pytest

from rclpy.time import Time

from uno_q_base.odometry import (
    valid_odometry,
    yaw_to_quaternion,
    convert_pose_covariance,
    create_odometry,
    create_transform
)


def sample():

    return {
        "valid": True,
        "velocity_valid": True,

        "x_m": 1.0,
        "y_m": 2.0,

        "yaw_rad": math.pi / 2,

        "linear_mps": 0.2,

        "angular_radps": 0.1,

        "pose_covariance": [
            [0.1, 0.01, 0.02],
            [0.01, 0.2, 0.03],
            [0.02, 0.03, 0.3]
        ]
    }


def test_valid_odometry():

    assert valid_odometry(sample())


def test_invalid_odometry():

    data = sample()

    data["valid"] = False

    assert not valid_odometry(data)


def test_nonfinite_odometry():

    data = sample()

    data["x_m"] = float("nan")

    assert not valid_odometry(data)


def test_quaternion_zero():

    assert yaw_to_quaternion(0.0) == (
        0.0, 0.0, 0.0, 1.0
    )


def test_quaternion_ninety_degrees():

    q = yaw_to_quaternion(math.pi / 2)

    assert q[2] == pytest.approx(
        math.sqrt(0.5)
    )

    assert q[3] == pytest.approx(
        math.sqrt(0.5)
    )


def test_covariance_mapping():

    covariance = convert_pose_covariance(
        sample()
    )

    assert len(covariance) == 36

    assert covariance[0] == 0.1

    assert covariance[7] == 0.2

    assert covariance[35] == 0.3

    assert covariance[5] == 0.02

    assert covariance[30] == 0.02

    assert covariance[14] == 1e6


def test_odometry_message():

    stamp = Time(
        nanoseconds=1000000000
    ).to_msg()

    msg = create_odometry(
        sample(),
        stamp,
        "odom",
        "base_link"
    )

    assert msg.header.frame_id == "odom"

    assert msg.child_frame_id == "base_link"

    assert msg.pose.pose.position.x == 1.0

    assert msg.pose.pose.position.y == 2.0

    assert msg.twist.twist.linear.x == 0.2

    assert msg.twist.twist.angular.z == 0.1


def test_transform():

    stamp = Time(
        nanoseconds=1000000000
    ).to_msg()

    msg = create_odometry(
        sample(),
        stamp,
        "odom",
        "base_link"
    )

    tf = create_transform(msg)

    assert tf.header == msg.header

    assert tf.child_frame_id == msg.child_frame_id

    assert tf.transform.translation.x == 1.0

    assert tf.transform.translation.y == 2.0

    assert tf.transform.rotation == (
        msg.pose.pose.orientation
    )
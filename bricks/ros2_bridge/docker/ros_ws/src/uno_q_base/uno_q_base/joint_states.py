"""
Convert measured cumulative wheel distances
to ROS 2 wheel joint positions.
"""

import math

from sensor_msgs.msg import JointState


WHEEL_JOINT_NAMES = (

    "left_wheel_joint",

    "right_wheel_joint"

)


def finite(value):

    return (

        type(value) in (int, float)

        and math.isfinite(value)

    )


def create_wheel_joint_state(
    wheel_odom,
    stamp,
    wheel_radius_m
):

    if (

        not finite(wheel_radius_m)

        or wheel_radius_m <= 0

    ):

        raise ValueError("Invalid wheel radius.")

    if (

        not isinstance(wheel_odom, dict)

        or wheel_odom.get("valid") is not True

    ):

        return None

    left = wheel_odom.get(
        "left_distance_m"
    )

    right = wheel_odom.get(
        "right_distance_m"
    )

    if not (

        finite(left)

        and finite(right)

    ):

        return None

    positions = [

        float(left) / wheel_radius_m,

        float(right) / wheel_radius_m

    ]

    if not all(
        math.isfinite(v) for v in positions
    ):

        return None

    msg = JointState()

    msg.header.stamp = stamp

    msg.name = list(
        WHEEL_JOINT_NAMES
    )

    msg.position = positions

    # No fabricated velocity or effort estimates.

    msg.velocity = []

    msg.effort = []

    return msg

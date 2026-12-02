import math

import pytest

from rclpy.time import Time

from uno_q_base.joint_states import (
    create_wheel_joint_state
)


RADIUS = 0.0325


def create(left, right):

    return create_wheel_joint_state(

        {

            "valid": True,

            "left_distance_m": left,

            "right_distance_m": right

        },

        Time(nanoseconds=123456789).to_msg(),

        RADIUS

    )


def test_stationary():

    msg = create(0.0, 0.0)

    assert msg.name == [

        "left_wheel_joint",

        "right_wheel_joint"

    ]

    assert msg.position == [0.0, 0.0]

    assert msg.velocity == []

    assert msg.effort == []


def test_one_revolution():

    distance = 2.0 * math.pi * RADIUS

    msg = create(distance, distance)

    assert msg.position == pytest.approx([

        2.0 * math.pi,

        2.0 * math.pi

    ])


def test_reverse():

    msg = create(-RADIUS, -RADIUS)

    assert msg.position == [-1.0, -1.0]


def test_left_turn():

    msg = create(-RADIUS, RADIUS)

    assert msg.position == [-1.0, 1.0]


def test_invalid_distance():

    assert create(None, 0.0) is None

    assert create(float("nan"), 0.0) is None


def test_invalid_radius():

    with pytest.raises(ValueError):

        create_wheel_joint_state(

            {},

            Time().to_msg(),

            0.0

        )

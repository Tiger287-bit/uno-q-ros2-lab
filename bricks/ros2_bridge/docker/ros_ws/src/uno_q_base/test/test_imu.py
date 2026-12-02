from uno_q_base.imu import create_imu_message


def snapshot():

    return {
        "valid": True,
        "six_axis_valid": True,
        "sample_count": 1000,
        "age_ms": 5,
        "linear_acceleration_mps2": {
            "x": 0.1,
            "y": -0.2,
            "z": 9.81
        },
        "angular_velocity_radps": {
            "x": 0.01,
            "y": -0.01,
            "z": 0.02
        }
    }


def test_message_values():

    msg = create_imu_message(
        snapshot(),
        10000000000
    )

    assert msg.header.frame_id == "imu_link"

    assert msg.linear_acceleration.z == 9.81

    assert msg.angular_velocity.z == 0.02

    assert msg.orientation_covariance[0] == -1.0

    assert msg.header.stamp.sec == 9

    assert msg.header.stamp.nanosec == 995000000


def test_invalid_imu():

    data = snapshot()
    data["valid"] = False

    assert create_imu_message(
        data, 10000000000
    ) is None


def test_stale_imu():

    data = snapshot()
    data["age_ms"] = 51

    assert create_imu_message(
        data, 10000000000
    ) is None


def test_nonfinite_measurement():

    data = snapshot()
    data["angular_velocity_radps"]["x"] = float("nan")

    assert create_imu_message(
        data, 10000000000
    ) is None


def test_missing_six_axis():

    data = snapshot()
    data.pop("linear_acceleration_mps2")

    assert create_imu_message(
        data, 10000000000
    ) is None

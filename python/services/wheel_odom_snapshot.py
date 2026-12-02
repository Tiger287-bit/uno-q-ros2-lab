"""
@description : MCU 轮式里程计快照解析
"""

import math


WHEEL_ODOM_SNAPSHOT_FIELDS = 10


def parse_wheel_odom_snapshot(parts):
    """
    @description : 解析轮式里程计状态
    @param parts : 10 个 CSV 字段
    @return : 轮式里程计状态字典
    """

    if len(parts) != WHEEL_ODOM_SNAPSHOT_FIELDS:

        raise ValueError(
            "Invalid wheel odometry snapshot length."
        )

    valid = int(parts[0])

    if valid not in (0, 1):

        raise ValueError(
            "Invalid wheel odometry valid flag."
        )

    values = [
        float(value)
        for value in parts[1:]
    ]

    if not all(math.isfinite(v) for v in values):

        raise ValueError(
            "Invalid wheel odometry numeric value."
        )

    (
        x_m,
        y_m,
        yaw_rad,
        linear_mps,
        angular_radps,
        right_distance_m,
        left_distance_m,
        total_distance_m,
        sample_interval_ms
    ) = values

    if abs(yaw_rad) > math.pi + 0.000001:

        raise ValueError(
            "Wheel odometry yaw out of range."
        )

    if total_distance_m < 0:

        raise ValueError(
            "Invalid total travel distance."
        )

    if not 0 <= sample_interval_ms <= 50.001:

        raise ValueError(
            "Invalid odometry sample interval."
        )

    valid = bool(valid)

    velocity_valid = (
        valid and sample_interval_ms > 0
    )

    return {
        "valid": valid,

        "source": "wheel_encoder",

        "frame_id": "odom",

        "child_frame_id": "base_footprint",

        "x_m": x_m if valid else None,

        "y_m": y_m if valid else None,

        "yaw_rad": yaw_rad if valid else None,

        "yaw_deg": (
            math.degrees(yaw_rad)
            if valid else None
        ),

        "linear_mps": (
            linear_mps
            if velocity_valid else None
        ),

        "angular_radps": (
            angular_radps
            if velocity_valid else None
        ),

        "velocity_valid": velocity_valid,

        "right_distance_m": (
            right_distance_m if valid else None
        ),

        "left_distance_m": (
            left_distance_m if valid else None
        ),

        "total_distance_m": (
            total_distance_m if valid else None
        ),

        "sample_interval_ms": (
            sample_interval_ms if valid else None
        )
    }

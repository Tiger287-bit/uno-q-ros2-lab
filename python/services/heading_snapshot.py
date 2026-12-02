"""
@description : 航向 PID 状态解析
"""

import math


HEADING_SNAPSHOT_FIELDS = 11


def parse_heading_snapshot(parts):
    """
    @description : 解析航向 PID 状态
    @param parts : 11 个 CSV 字段
    @return      : 航向 PID 状态字典
    """

    if len(parts) != HEADING_SNAPSHOT_FIELDS:
        raise ValueError(
            "Invalid heading snapshot length."
        )

    active = int(parts[0])

    if active not in (0, 1):
        raise ValueError(
            "Invalid heading active flag."
        )

    values = [float(value) for value in parts[1:]]

    if not all(math.isfinite(v) for v in values):
        raise ValueError(
            "Invalid heading numeric value."
        )

    (
        target_yaw_rad,
        actual_yaw_rad,
        error_rad,
        actual_angular_radps,
        integral_radps,
        correction_radps,
        sample_interval_ms,
        kp,
        ki,
        kd
    ) = values

    if not (
        0.0 <= kp <= 5.0
        and 0.0 <= ki <= 2.0
        and 0.0 <= kd <= 1.0
    ):
        raise ValueError(
            "Invalid heading PID gains."
        )

    if abs(correction_radps) > 0.500001:
        raise ValueError(
            "Heading correction out of range."
        )

    if sample_interval_ms < 0.0:
        raise ValueError(
            "Invalid heading sample interval."
        )

    return {
        "active": bool(active),

        "target_yaw_rad": target_yaw_rad if active else None,

        "target_yaw_deg": (
            math.degrees(target_yaw_rad)
            if active else None
        ),

        "actual_yaw_deg": (
            math.degrees(actual_yaw_rad)
            if active else None
        ),

        "error_rad": error_rad if active else None,

        "error_deg": (
            math.degrees(error_rad)
            if active else None
        ),

        "actual_angular_radps": (
            actual_angular_radps
            if active else None
        ),

        "integral_radps": integral_radps,

        "correction_radps": correction_radps,

        "sample_interval_ms": sample_interval_ms,

        "kp": kp,
        "ki": ki,
        "kd": kd
    }
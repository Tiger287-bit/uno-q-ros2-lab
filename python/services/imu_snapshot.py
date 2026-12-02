"""
@description : IMU 航向状态快照解析
"""

import math


# =====================================================
# 1. 协议配置
# =====================================================

IMU_SNAPSHOT_FIELDS = 21

IMU_CALIBRATION_SAMPLES = 300

IMU_MAX_SAMPLE_AGE_MS = 50

IMU_STATUS = {
    0: "calibrating",
    1: "ready",
    2: "error",
    3: "paused",
    4: "unavailable"
}


# =====================================================
# 2. IMU 快照解析
# =====================================================

def parse_imu_snapshot(parts):
    """
    @description : 解析 MCU IMU 航向快照
    @param parts : 21 个 CSV 字段
    @return      : IMU 状态字典
    """

    if len(parts) != IMU_SNAPSHOT_FIELDS:
        raise ValueError("Invalid IMU snapshot length.")

    initialized = int(parts[0])

    who_am_i = int(parts[1])

    status = int(parts[2])

    calibrated = int(parts[3])

    valid = int(parts[4])

    calibration_count = int(parts[5])

    sample_count = int(parts[6])

    error_count = int(parts[7])

    age_ms = int(parts[8])

    yaw_rad = float(parts[9])

    continuous_yaw_rad = float(parts[10])

    yaw_rate_radps = float(parts[11])

    gyro_bias_z_radps = float(parts[12])

    sample_interval_ms = float(parts[13])

    max_read_us = int(parts[14])

    # -----------------------------------------
    # 2.1 状态验证
    # -----------------------------------------

    if status not in IMU_STATUS:
        raise ValueError("Invalid IMU runtime status.")

    if any(
        flag not in (0, 1)
        for flag in (
            initialized,
            calibrated,
            valid
        )
    ):
        raise ValueError("Invalid IMU flags.")

    if not 0 <= who_am_i <= 255:
        raise ValueError("Invalid IMU chip ID.")

    if not 0 <= calibration_count <= IMU_CALIBRATION_SAMPLES:
        raise ValueError("Invalid calibration count.")

    if any(
        value < 0
        for value in (
            sample_count,
            error_count,
            max_read_us
        )
    ):
        raise ValueError("Invalid IMU counter.")

    if age_ms < -1:
        raise ValueError("Invalid IMU sample age.")

    # -----------------------------------------
    # 2.2 数值验证
    # -----------------------------------------

    if not all(
        math.isfinite(value)
        for value in (
            yaw_rad,
            continuous_yaw_rad,
            yaw_rate_radps,
            gyro_bias_z_radps,
            sample_interval_ms
        )
    ):
        raise ValueError("Invalid IMU numeric data.")

    if sample_interval_ms < 0:
        raise ValueError("Invalid IMU sample interval.")

    # -----------------------------------------
    # 2.3 航向数据有效性
    # -----------------------------------------

    ready = bool(
        initialized
        and who_am_i == 0x6A
        and status == 1
        and calibrated
        and valid
        and calibration_count == IMU_CALIBRATION_SAMPLES
        and 0 <= age_ms <= IMU_MAX_SAMPLE_AGE_MS
    )

    status_name = IMU_STATUS[status]

    if status_name == "ready" and not ready:
        status_name = "error"

    # The six-axis extension is independent of yaw validity.
    # Do not fabricate measurements when it is unavailable.
    try:
        six_axis = [
            float(value) for value in parts[15:21]
        ]

        six_axis_valid = (
            ready
            and len(six_axis) == 6
            and all(math.isfinite(v) for v in six_axis)
        )

    except (ValueError, TypeError, OverflowError):

        six_axis = []
        six_axis_valid = False

    linear_acceleration = None
    angular_velocity = None

    if six_axis_valid:

        linear_acceleration = dict(
            zip(("x", "y", "z"), six_axis[:3])
        )

        angular_velocity = dict(
            zip(("x", "y", "z"), six_axis[3:])
        )

    return {
        "six_axis_valid": bool(six_axis_valid),

        "linear_acceleration_mps2": linear_acceleration,

        "angular_velocity_radps": angular_velocity,

        "initialized": bool(initialized),

        "who_am_i": f"0x{who_am_i:02X}",

        "status": status_name,

        "calibrated": bool(calibrated),

        "valid": ready,

        "calibration_count": calibration_count,

        "calibration_samples": IMU_CALIBRATION_SAMPLES,

        "calibration_progress": round(
            calibration_count /
            IMU_CALIBRATION_SAMPLES * 100,
            2
        ),

        "sample_count": sample_count,

        "error_count": error_count,

        "age_ms": age_ms if age_ms >= 0 else None,

        "yaw_rad": yaw_rad if ready else None,

        "yaw_deg": (
            round(math.degrees(yaw_rad), 4)
            if ready else None
        ),

        "continuous_yaw_rad": (
            continuous_yaw_rad
            if ready else None
        ),

        "continuous_yaw_deg": (
            round(math.degrees(continuous_yaw_rad), 4)
            if ready else None
        ),

        "yaw_rate_radps": (
            yaw_rate_radps
            if ready else None
        ),

        "gyro_bias_z_radps": (
            gyro_bias_z_radps
            if calibrated else None
        ),

        "sample_interval_ms": (
            sample_interval_ms
            if ready else None
        ),

        "max_read_us": max_read_us
    }
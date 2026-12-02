"""
@description : 雷达内部扫描帧转换为ROS2 LaserScan
"""

import math

from rclpy.time import Time
from sensor_msgs.msg import LaserScan


BINS = 360

MIN_RANGE_MM = 50

MAX_RANGE_MM = 12000

ANGLE_INCREMENT = math.pi / 180.0


def create_laser_scan(
    snapshot,
    frame_id="laser_link",
    clockwise=True,
    angle_offset_deg=0
):
    """
    @description : 校验雷达扫描帧并生成标准消息
    @param snapshot         : 内部雷达扫描帧
    @param frame_id         : 雷达TF坐标系
    @param clockwise        : 原始角度是否顺时针增长
    @param angle_offset_deg : ROS角度零点偏移，单位度
    @return                 : LaserScan消息
    """

    if not isinstance(snapshot, dict):
        raise ValueError("Invalid snapshot")

    if snapshot.get("schema_version") != 1:
        raise ValueError("Invalid snapshot schema")

    stamp_ns = snapshot.get("stamp_ns")

    period_ms = snapshot.get("period_ms")

    ranges = snapshot.get("ranges_mm")

    observed = snapshot.get("observed")

    if type(stamp_ns) is not int or stamp_ns <= 0:
        raise ValueError("Invalid scan timestamp")

    if (
        type(period_ms) is not int
        or not 50 <= period_ms <= 300
    ):
        raise ValueError("Invalid scan period")

    if (
        not isinstance(ranges, (list, tuple))
        or not isinstance(observed, (list, tuple))
        or len(ranges) != BINS
        or len(observed) != BINS
    ):
        raise ValueError("Invalid scan arrays")

    if (
        not isinstance(frame_id, str)
        or not frame_id
        or type(clockwise) is not bool
        or type(angle_offset_deg) is not int
    ):
        raise ValueError("Invalid scan configuration")

    # 未观测或无有效测距的分箱保留为NaN。
    # 不将它们解释为零米障碍物或可通行空间。
    distances = [float("nan")] * BINS

    for raw_index in range(BINS):

        value = ranges[raw_index]

        seen = observed[raw_index]

        if (
            type(value) is not int
            or type(seen) is not bool
        ):
            raise ValueError("Invalid measurement type")

        if value == 0:
            continue

        if (
            not seen
            or not MIN_RANGE_MM <= value <= MAX_RANGE_MM
        ):
            raise ValueError("Invalid measurement")

        # ROS正角方向为绕Z轴逆时针。
        direction = -1 if clockwise else 1

        ros_index = (
            direction * raw_index
            + angle_offset_deg
        ) % BINS

        # 毫米转换为米。
        distances[ros_index] = value / 1000.0

    msg = LaserScan()

    msg.header.stamp = Time(
        nanoseconds=stamp_ns
    ).to_msg()

    msg.header.frame_id = frame_id

    msg.angle_min = 0.0

    msg.angle_increment = ANGLE_INCREMENT

    msg.angle_max = (
        (BINS - 1) * ANGLE_INCREMENT
    )

    # 已进行角度分箱与重排，暂不伪造逐点采集时间。
    # 本版本只允许静态可视化。
    msg.time_increment = 0.0

    msg.scan_time = period_ms / 1000.0

    msg.range_min = MIN_RANGE_MM / 1000.0

    msg.range_max = MAX_RANGE_MM / 1000.0

    msg.ranges = distances

    # MCU当前没有传输强度数据。
    msg.intensities = []

    return msg

"""
@description : LaserScan消息转换单元测试
"""

import math
import pytest

from uno_q_base.laser_scan import create_laser_scan


def make_snapshot():
    """
    @description : 构造用于测试的扫描帧
    @return      : 测试扫描帧字典
    """

    ranges = [0] * 360

    ranges[0] = 1000
    ranges[90] = 2000

    return {
        "schema_version": 1,
        "stamp_ns": 10_000_000_000,
        "period_ms": 100,
        "ranges_mm": ranges,
        "observed": [True] * 360
    }


def test_scan_format():
    """
    @description : 验证标准LaserScan字段及单位转换
    """

    msg = create_laser_scan(make_snapshot())

    assert msg.header.frame_id == "laser_link"

    assert len(msg.ranges) == 360

    assert msg.header.stamp.sec == 10

    assert msg.scan_time == pytest.approx(0.1)

    assert msg.angle_increment == pytest.approx(
        math.pi / 180
    )

    assert msg.ranges[0] == pytest.approx(1.0)


def test_clockwise_conversion():
    """
    @description : 验证顺时针角度转换为ROS逆时针角度
    """

    msg = create_laser_scan(
        make_snapshot(),
        clockwise=True
    )

    assert msg.ranges[270] == pytest.approx(2.0)

    assert math.isnan(msg.ranges[90])


def test_angle_offset():
    """
    @description : 验证雷达安装零角偏移
    """

    msg = create_laser_scan(
        make_snapshot(),
        angle_offset_deg=90
    )

    assert msg.ranges[90] == pytest.approx(1.0)

    assert msg.ranges[0] == pytest.approx(2.0)


def test_invalid_range():
    """
    @description : 验证非法距离拒绝机制
    """

    data = make_snapshot()

    data["ranges_mm"][0] = 13000

    with pytest.raises(ValueError):

        create_laser_scan(data)


def test_invalid_length():
    """
    @description : 验证错误数组长度拒绝机制
    """

    data = make_snapshot()

    data["ranges_mm"].pop()

    with pytest.raises(ValueError):

        create_laser_scan(data)

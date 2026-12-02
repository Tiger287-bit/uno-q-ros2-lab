"""
@description : UNO Q ROS 2 底盘诊断消息转换
"""

from diagnostic_msgs.msg import (
    DiagnosticArray,
    DiagnosticStatus,
    KeyValue
)


def create_diagnostics(
    stamp,
    level,
    message,
    values
):
    """
    @description : 创建标准 ROS 2 诊断消息
    @param stamp : ROS 2 时间戳
    @param level : 诊断等级
    @param message : 状态说明
    @param values : 诊断参数字典
    @return : DiagnosticArray
    """

    status = DiagnosticStatus()

    status.name = "UNO Q: Robot Base"

    status.hardware_id = "uno_q"

    status.level = level

    status.message = message

    status.values = [
        KeyValue(
            key=str(key),
            value=str(value)
        )
        for key, value in values.items()
    ]

    result = DiagnosticArray()

    result.header.stamp = stamp

    result.status = [status]

    return result
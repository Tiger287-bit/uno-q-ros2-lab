"""
@description : UNO Q Robot手柄安全遥控启动文件
"""

from launch import LaunchDescription

from launch.actions import DeclareLaunchArgument

from launch.substitutions import LaunchConfiguration

from launch_ros.actions import Node

from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    """
    @description : 创建手柄驱动及安全控制节点
    @return      : ROS2启动描述
    """

    # 默认使用测试话题，避免直接驱动底盘。
    output_topic = DeclareLaunchArgument(
        "output_topic",
        default_value="/cmd_vel_joy_test"
    )

    device_id = DeclareLaunchArgument(
        "device_id",
        default_value="0"
    )

    # 官方通用手柄驱动。
    joy = Node(
        package="joy",
        executable="joy_node",
        name="uno_q_joy",
        output="screen",
        parameters=[{
            "device_id": ParameterValue(
                LaunchConfiguration("device_id"),
                value_type=int
            ),
            "deadzone": 0.10,
            "autorepeat_rate": 50.0,
            "sticky_buttons": False,
            "coalesce_interval_ms": 1
        }]
    )

    # 自研手柄安全控制节点。
    safety = Node(
        package="uno_q_bringup",
        executable="joy_safety_node",
        name="uno_q_joy_safety",
        output="screen",
        remappings=[
            (
                "cmd_vel",
                LaunchConfiguration("output_topic")
            )
        ]
    )

    return LaunchDescription([
        output_topic,
        device_id,
        joy,
        safety
    ])

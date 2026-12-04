"""
@description : UNO Q Robot无线手柄启动文件
             : 默认输出至独立测试话题
"""

import os

from ament_index_python.packages import (
    get_package_share_directory
)

from launch import LaunchDescription

from launch.actions import DeclareLaunchArgument

from launch.substitutions import LaunchConfiguration

from launch_ros.actions import Node

from launch_ros.parameter_descriptions import (
    ParameterValue
)


def generate_launch_description():
    """
    @description : 创建手柄驱动及速度转换节点
    @return      : ROS2启动描述
    """

    package_dir = get_package_share_directory(
        "uno_q_bringup"
    )

    config_file = os.path.join(
        package_dir,
        "config",
        "joystick.yaml"
    )

    # 默认使用测试话题，避免启动后直接控制电机。
    output_topic = DeclareLaunchArgument(
        "output_topic",
        default_value="/cmd_vel_joy_test"
    )

    device_id = DeclareLaunchArgument(
        "device_id",
        default_value="0"
    )

    config = DeclareLaunchArgument(
        "config_file",
        default_value=config_file
    )

    # SDL标准游戏手柄驱动。
    joy = Node(
        package="joy",
        executable="joy_node",
        name="uno_q_joy",
        output="screen",
        parameters=[
            LaunchConfiguration("config_file"),
            {
                "device_id": ParameterValue(
                    LaunchConfiguration("device_id"),
                    value_type=int
                )
            }
        ]
    )

    # 将手柄摇杆转换为底盘速度指令。
    teleop = Node(
        package="teleop_twist_joy",
        executable="teleop_node",
        name="uno_q_joy_teleop",
        output="screen",
        parameters=[
            LaunchConfiguration("config_file")
        ],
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
        config,
        joy,
        teleop
    ])

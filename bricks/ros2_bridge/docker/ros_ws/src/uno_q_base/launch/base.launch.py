"""
@description : UNO Q 底盘功能包启动文件
"""

import os

from ament_index_python.packages import (
    get_package_share_directory
)

from launch import LaunchDescription

from launch.actions import (
    DeclareLaunchArgument
)

from launch.substitutions import (
    LaunchConfiguration
)

from launch_ros.actions import Node


def generate_launch_description():
    """
    @description : 创建底盘节点启动描述
    """

    package_dir = get_package_share_directory(
        "uno_q_base"
    )

    default_config = os.path.join(
        package_dir,
        "config",
        "base.yaml"
    )

    config_file = DeclareLaunchArgument(
        "config_file",

        default_value=default_config,

        description="UNO Q base configuration"
    )

    base_node = Node(
        package="uno_q_base",

        executable="base_node",

        name="uno_q_base_node",

        output="screen",

        parameters=[
            LaunchConfiguration("config_file")
        ]
    )

    # 雷达节点独立于底盘里程计处理。

    lidar_node = Node(
        package="uno_q_base",

        executable="lidar_node",

        name="uno_q_lidar_node",

        output="screen",

        parameters=[
            os.path.join(
                package_dir,
                "config",
                "lidar.yaml"
            )
        ]
    )

    return LaunchDescription([
        config_file,
        base_node,
        lidar_node
    ])
"""
@description : UNO Q机器人系统及SLAM管理器统一启动
"""

import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription

from launch.actions import (
    IncludeLaunchDescription,
    ExecuteProcess
)

from launch.launch_description_sources import (
    PythonLaunchDescriptionSource
)


def generate_launch_description():
    """
    @description : 启动原有机器人系统及地图管理器
    """

    bringup = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory(
                    "uno_q_bringup"
                ),
                "launch",
                "bringup.launch.py"
            )
        )
    )

    slam_manager = ExecuteProcess(
        cmd=[
            "python3",
            "-u",
            "/opt/uno_q_slam/web/slam_manager.py"
        ],
        output="screen"
    )

    return LaunchDescription([
        bringup,
        slam_manager
    ])

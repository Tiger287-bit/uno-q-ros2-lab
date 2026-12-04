"""
@description : UNO Q Robot ROS 2 系统统一启动文件
"""

import os

from ament_index_python.packages import (
    get_package_share_directory
)

from launch import LaunchDescription

from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription
)

from launch.substitutions import (
    LaunchConfiguration
)

from launch.launch_description_sources import (
    AnyLaunchDescriptionSource,
    PythonLaunchDescriptionSource
)


from launch.conditions import IfCondition


def generate_launch_description():
    """
    @description : 创建机器人系统启动描述
    """

    # =================================================
    # 1. rosbridge 参数
    # =================================================

    rosbridge_port = DeclareLaunchArgument(
        "rosbridge_port",
        default_value="9090"
    )

    rosbridge_address = DeclareLaunchArgument(
        "rosbridge_address",
        default_value="0.0.0.0"
    )

    # =================================================
    # 2. rosbridge Server
    # =================================================

    rosbridge_launch_path = os.path.join(

        get_package_share_directory(
            "rosbridge_server"
        ),

        "launch",

        "rosbridge_websocket_launch.xml"
    )

    rosbridge = IncludeLaunchDescription(

        AnyLaunchDescriptionSource(
            rosbridge_launch_path
        ),

        launch_arguments={
            "port": LaunchConfiguration(
                "rosbridge_port"
            ),

            "address": LaunchConfiguration(
                "rosbridge_address"
            )
        }.items()
    )

    # =================================================
    # 3. UNO Q 底盘系统
    # =================================================

    base_launch_path = os.path.join(

        get_package_share_directory(
            "uno_q_base"
        ),

        "launch",

        "base.launch.py"
    )

    base = IncludeLaunchDescription(

        PythonLaunchDescriptionSource(
            base_launch_path
        )
    )

    # =================================================
    # 4. 统一启动
    # =================================================

    description = IncludeLaunchDescription(

        PythonLaunchDescriptionSource(

            os.path.join(

                get_package_share_directory(
                    "uno_q_description"
                ),

                "launch",

                "description.launch.py"

            )

        )

    )

    enable_foxglove = DeclareLaunchArgument(

        "enable_foxglove",

        default_value="true"

    )

    foxglove = IncludeLaunchDescription(

        PythonLaunchDescriptionSource(

            os.path.join(

                get_package_share_directory(
                    "uno_q_bringup"
                ),

                "launch",

                "foxglove.launch.py"

            )

        ),

        condition=IfCondition(
            LaunchConfiguration("enable_foxglove")
        )

    )

    # 默认启动无线手柄。
    enable_joystick = DeclareLaunchArgument(
        "enable_joystick",
        default_value="true"
    )

    joystick = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory("uno_q_bringup"),
                "launch",
                "joystick_control.launch.py"
            )
        ),
        condition=IfCondition(
            LaunchConfiguration("enable_joystick")
        )
    )

    return LaunchDescription([
        rosbridge_port,
        rosbridge_address,
        rosbridge,
        base,
        description,
        enable_foxglove,
        foxglove,
        enable_joystick,
        joystick
    ])
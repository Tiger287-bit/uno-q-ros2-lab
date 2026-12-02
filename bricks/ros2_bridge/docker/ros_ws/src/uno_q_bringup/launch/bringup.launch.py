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

from launch.substitutions import LaunchConfiguration

from launch.launch_description_sources import (
    AnyLaunchDescriptionSource
)


# =====================================================
# 1. ROS 2 系统启动配置
# =====================================================

def generate_launch_description():
    """
    @description : 创建 UNO Q ROS 2 系统启动描述
    @return : LaunchDescription 启动描述对象
    """

    # ---------------------------------------------
    # 1.1 WebSocket 服务参数
    # ---------------------------------------------

    rosbridge_port = DeclareLaunchArgument(

        "rosbridge_port",

        default_value="9090",

        description="Rosbridge WebSocket port"

    )

    rosbridge_address = DeclareLaunchArgument(

        "rosbridge_address",

        default_value="0.0.0.0",

        description="Rosbridge listening address"

    )

    # ---------------------------------------------
    # 1.2 查找 rosbridge 官方 Launch
    # ---------------------------------------------

    rosbridge_launch_path = os.path.join(

        get_package_share_directory(
            "rosbridge_server"
        ),

        "launch",

        "rosbridge_websocket_launch.xml"

    )

    # ---------------------------------------------
    # 1.3 启动 rosbridge Server
    # ---------------------------------------------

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

    # ---------------------------------------------
    # 1.4 统一启动
    # ---------------------------------------------

    return LaunchDescription([

        rosbridge_port,

        rosbridge_address,

        rosbridge

    ])
"""
UNO Q CAD robot description.
"""

from pathlib import Path

from ament_index_python.packages import (
    get_package_share_directory
)

from launch import LaunchDescription

from launch_ros.actions import Node

from launch_ros.parameter_descriptions import (
    ParameterValue
)


def generate_launch_description():

    package_path = Path(
        get_package_share_directory(
            "uno_q_description"
        )
    )

    urdf_path = (
        package_path / "urdf/unoq.urdf"
    )

    robot_description = urdf_path.read_text(
        encoding="utf-8"
    )

    publisher = Node(

        package="robot_state_publisher",

        executable="robot_state_publisher",

        name="robot_state_publisher",

        output="screen",

        parameters=[{

            "robot_description": ParameterValue(
                robot_description,
                value_type=str
            ),

            "use_sim_time": False,

            "publish_frequency": 20.0

        }]

    )

    return LaunchDescription([
        publisher
    ])

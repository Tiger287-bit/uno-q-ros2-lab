"""
Read-only Foxglove visualization bridge.
"""

from launch import LaunchDescription

from launch_ros.actions import Node


def generate_launch_description():

    bridge = Node(

        package="foxglove_bridge",

        executable="foxglove_bridge",

        name="foxglove_bridge",

        output="screen",

        parameters=[{

            "port": 8765,

            "address": "0.0.0.0",

            "use_sim_time": False,

            # Visualization only.
            # Do not permit client motion commands,
            # service calls or parameter writes.

            "capabilities": [

                "connectionGraph",

                "assets"

            ],

            # Allow only the installed robot model.

            "asset_uri_allowlist": [

                r"^package://uno_q_description/meshes/[A-Za-z0-9_-]+[.]stl$",

                r"^package://uno_q_description/urdf/unoq[.]urdf$"

            ],

            # The original LiDAR mesh exceeds 10 MB.
            # Used by bridge versions supporting this parameter.

            "send_buffer_limit": 67108864

        }]

    )

    return LaunchDescription([
        bridge
    ])

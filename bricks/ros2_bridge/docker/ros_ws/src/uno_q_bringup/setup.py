import os

from glob import glob

from setuptools import find_packages, setup


package_name = "uno_q_bringup"


setup(

    name=package_name,

    version="0.1.0",

    packages=find_packages(
        exclude=["test"]
    ),

    data_files=[

        (
            "share/ament_index/resource_index/packages",
            ["resource/" + package_name]
        ),

        (
            "share/" + package_name,
            ["package.xml"]
        ),

        (
            os.path.join(
                "share",
                package_name,
                "launch"
            ),

            glob("launch/*.launch.py")
        ),

        (
            os.path.join(
                "share",
                package_name,
                "config"
            ),

            glob("config/*.yaml")
        )

    ],

    install_requires=["setuptools"],

    zip_safe=True,

    maintainer="Tiger287-bit",

    maintainer_email="ubuntu@todo.todo",

    description="ROS 2 bringup package for UNO Q Robot",

    license="TODO: License declaration",

    extras_require={
        "test": ["pytest"]
    },

    entry_points={
        "console_scripts": [
            "joy_safety_node = uno_q_bringup.joy_safety_node:main",
            "joy_control_node = uno_q_bringup.joy_control_node:main"
        ]
    }

)
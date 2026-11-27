#!/usr/bin/env python3

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    package_share = get_package_share_directory("leg_detector")
    detector_launch = os.path.join(
        package_share, "launch", "demo_stationary_python.launch.py"
    )
    rviz_config = os.path.join(
        package_share,
        "rosbag",
        "demos",
        "rviz",
        "demo_stationary_simple_environment.rviz",
    )
    bag_path = LaunchConfiguration("bag_path")

    detector = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(detector_launch),
        launch_arguments={"bag_path": bag_path}.items(),
    )
    rviz = ExecuteProcess(
        cmd=[
            "env",
            "-u",
            "GTK_PATH",
            "-u",
            "GTK_EXE_PREFIX",
            "-u",
            "GIO_MODULE_DIR",
            "-u",
            "GSETTINGS_SCHEMA_DIR",
            "-u",
            "LOCPATH",
            "-u",
            "GTK_IM_MODULE_FILE",
            "-u",
            "GTK_MODULES",
            "ros2",
            "run",
            "rviz2",
            "rviz2",
            "-d",
            rviz_config,
        ],
        output="screen",
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "bag_path",
                default_value=os.path.join(
                    os.path.expanduser("~"),
                    "rosbags",
                    "demo_stationary_simple_environment_ros2",
                ),
                description="Path to a ROS 2 bag containing a /scan topic",
            ),
            detector,
            rviz,
        ]
    )

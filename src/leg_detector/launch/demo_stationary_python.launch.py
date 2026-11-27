#!/usr/bin/env python3

import os

import launch
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node



def generate_launch_description():
    package_share = get_package_share_directory("leg_detector")
    ros2_bag = LaunchConfiguration("bag_path")
    forest_file = os.path.join(
        package_share, "config", "trained_leg_detector_res=0.33.yaml"
    )
    fixed_frame = "laser"
    use_sim_time = {"use_sim_time": False}

    bag = launch.actions.ExecuteProcess(
        cmd=[
            "ros2",
            "bag",
            "play",
            "--loop",
            "--disable-keyboard-controls",
            ros2_bag,
        ],
        output="screen",
    )
    detector = Node(
        package="leg_detector",
        executable="detect_leg_clusters",
        name="detect_leg_clusters_python",
        parameters=[
            use_sim_time,
            {"forest_file": forest_file},
            {"scan_topic": "/scan", "fixed_frame": fixed_frame},
        ],
        output="screen",
    )
    tracker = Node(
        package="leg_detector",
        executable="joint_leg_tracker",
        name="joint_leg_tracker_python",
        parameters=[
            use_sim_time,
            {
                "scan_topic": "/scan",
                "fixed_frame": fixed_frame,
                "publish_people_frame": fixed_frame,
                "scan_frequency": 10.0,
            },
        ],
        output="screen",
    )
    mapping = Node(
        package="leg_detector",
        executable="local_occupancy_grid_mapping",
        name="local_occupancy_grid_mapping_python",
        parameters=[
            use_sim_time,
            {
                "scan_topic": "/scan",
                "fixed_frame": fixed_frame,
                "local_map_cells_per_side": 60,
            },
        ],
        output="screen",
    )
    inflated_scan = Node(
        package="leg_detector",
        executable="inflated_human_scan",
        name="inflated_human_scan_python",
        parameters=[use_sim_time, {"inflation_radius": 1.0}],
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
            bag,
            detector,
            tracker,
            mapping,
            inflated_scan,
        ]
    )

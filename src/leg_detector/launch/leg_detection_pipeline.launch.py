#!/usr/bin/env python3
"""Launch the leg detection and tracking pipeline."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import ExecuteProcess
from launch_ros.actions import Node


def generate_launch_description():
    detector_share = get_package_share_directory("leg_detector")
    forest_file = os.path.join(
        detector_share, "config", "trained_leg_detector_res=0.33.yaml"
    )
    rviz_config = os.path.join(
        detector_share, "config", "turtlebot3_house_python.rviz"
    )
    use_sim_time = {"use_sim_time": True}
    fixed_frame = "odom"
    scan_topic = "/scan"

    detector = Node(
        package="leg_detector",
        executable="detect_leg_clusters",
        name="detect_leg_clusters_python",
        parameters=[
            use_sim_time,
            {"forest_file": forest_file},
            {
                "scan_topic": scan_topic,
                "fixed_frame": fixed_frame,
                "detection_threshold": 0.75,
            },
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
                "scan_topic": scan_topic,
                "fixed_frame": fixed_frame,
                "publish_people_frame": fixed_frame,
                "scan_frequency": 5.0,
                "leg_pair_min_confidence": 0.75,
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
            {"scan_topic": scan_topic, "fixed_frame": fixed_frame},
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
            "--ros-args",
            "-p",
            "use_sim_time:=true",
        ],
        output="screen",
    )

    return LaunchDescription([detector, tracker, mapping, inflated_scan, rviz])

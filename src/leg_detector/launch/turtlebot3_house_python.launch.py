#!/usr/bin/env python3

import os

import launch
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    SetEnvironmentVariable,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    turtlebot3_share = get_package_share_directory("turtlebot3_gazebo")
    leg_detector_share = get_package_share_directory("leg_detector")
    house_launch = os.path.join(turtlebot3_share, "launch", "turtlebot3_house.launch.py")
    forest_file = os.path.join(
        leg_detector_share, "config", "trained_leg_detector_res=0.33.yaml"
    )
    rviz_config = os.path.join(
        leg_detector_share, "config", "turtlebot3_house_python.rviz"
    )
    use_sim_time = {"use_sim_time": True}
    fixed_frame = "odom"
    x_pose = LaunchConfiguration("x_pose")
    y_pose = LaunchConfiguration("y_pose")

    house = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(house_launch),
        launch_arguments={
            "use_sim_time": "true",
            "x_pose": x_pose,
            "y_pose": y_pose,
        }.items(),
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
                "scan_frequency": 5.0,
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
            {"scan_topic": "/scan", "fixed_frame": fixed_frame},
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
    rviz = launch.actions.ExecuteProcess(
        cmd=[
            "env",
            "-u", "GTK_PATH",
            "-u", "GTK_EXE_PREFIX",
            "-u", "GIO_MODULE_DIR",
            "-u", "GSETTINGS_SCHEMA_DIR",
            "-u", "LOCPATH",
            "-u", "GTK_IM_MODULE_FILE",
            "-u", "GTK_MODULES",
            "ros2", "run", "rviz2", "rviz2", "-d", rviz_config,
        ],
        output="screen",
    )

    return LaunchDescription([
        SetEnvironmentVariable(name="TURTLEBOT3_MODEL", value="burger"),
        DeclareLaunchArgument("x_pose", default_value="2.723843"),
        DeclareLaunchArgument("y_pose", default_value="4.717784"),
        house,
        detector,
        tracker,
        mapping,
        inflated_scan,
        rviz,
    ])

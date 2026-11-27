#!/usr/bin/env python3

import os

import launch
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, RegisterEventHandler
from launch.actions import SetEnvironmentVariable
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description():
    turtlebot3_share = get_package_share_directory("turtlebot3_gazebo")
    navigation_share = get_package_share_directory("turtlebot3_navigation2")
    nav2_share = get_package_share_directory("nav2_bringup")
    detector_share = get_package_share_directory("leg_detector")
    custom_map = os.path.join(
        os.path.expanduser("~"),
        "Desktop",
        "TFG-Turtlebot3",
        "mapas_auto",
        "casa_tfg.yaml",
    )
    if not os.path.isfile(custom_map):
        raise FileNotFoundError(f"Saved house map not found: {custom_map}")
    use_sim_time = {"use_sim_time": True}
    fixed_frame = "map"
    spawn_x = 2.723843
    spawn_y = 4.717784

    house = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(turtlebot3_share, "launch", "turtlebot3_house.launch.py")
        ),
        launch_arguments={
            "use_sim_time": "true",
            "x_pose": str(spawn_x),
            "y_pose": str(spawn_y),
        }.items(),
    )
    bicho = Node(
        package="turtlebot_bicho",
        executable="bicho",
        name="nodo_bicho",
        output="screen",
    )
    nav2 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nav2_share, "launch", "bringup_launch.py")
        ),
        launch_arguments={
            "map": custom_map,
            "params_file": os.path.join(
                navigation_share, "param", "humble", "burger.yaml"
            ),
            "use_sim_time": "true",
            "use_composition": "False",
        }.items(),
    )
    detector = Node(
        package="leg_detector",
        executable="detect_leg_clusters",
        name="detect_leg_clusters_python",
        parameters=[
            use_sim_time,
            {
                "forest_file": os.path.join(
                    detector_share, "config", "trained_leg_detector_res=0.33.yaml"
                )
            },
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
        parameters=[use_sim_time, {"scan_topic": "/scan", "fixed_frame": fixed_frame}],
        output="screen",
    )
    inflated_scan = Node(
        package="leg_detector",
        executable="inflated_human_scan",
        name="inflated_human_scan_python",
        parameters=[use_sim_time, {"inflation_radius": 1.0}],
        output="screen",
    )
    initial_pose = Node(
        package="leg_detector",
        executable="publish_initial_pose",
        name="publish_initial_pose",
        parameters=[
            use_sim_time,
            {"x": spawn_x, "y": spawn_y, "yaw": 0.0, "delay": 5.0},
        ],
        output="screen",
    )

    def start_bicho_after_initial_pose(event, _context):
        if event.returncode == 0:
            return [bicho]
        return []

    start_bicho_when_pose_is_published = RegisterEventHandler(
        OnProcessExit(
            target_action=initial_pose,
            on_exit=start_bicho_after_initial_pose,
        )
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
            "ros2", "run", "rviz2", "rviz2", "-d",
            os.path.join(detector_share, "config", "turtlebot3_house_nav2_legs.rviz"),
            "--ros-args", "-p", "use_sim_time:=true",
        ],
        output="screen",
    )

    clean_gtk = [
        SetEnvironmentVariable(name, "")
        for name in (
            "GTK_PATH",
            "GTK_EXE_PREFIX",
            "GIO_MODULE_DIR",
            "GSETTINGS_SCHEMA_DIR",
            "LOCPATH",
            "GTK_IM_MODULE_FILE",
            "GTK_MODULES",
        )
    ]
    return LaunchDescription(
        clean_gtk
        + [
            SetEnvironmentVariable("TURTLEBOT3_MODEL", "burger"),
            house,
            nav2,
            detector,
            tracker,
            mapping,
            inflated_scan,
            start_bicho_when_pose_is_published,
            initial_pose,
            rviz,
        ]
    )

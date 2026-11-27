#!/bin/bash

set -e

cd "$(dirname "$(readlink -f "$0")")"

source /opt/ros/humble/setup.bash
export TURTLEBOT3_MODEL=burger

echo "=== Compilando el workspace ==="
colcon build --symlink-install
source install/setup.bash

echo "=== Iniciando Gazebo, Bicho, Nav2, deteccion y RViz ==="
exec ros2 launch leg_detector turtlebot3_house_python_nav2.launch.py
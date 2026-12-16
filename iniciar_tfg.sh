#!/usr/bin/env bash

set -e -o pipefail

WORKSPACE="$(cd -- "$(dirname -- "$(readlink -f -- "${BASH_SOURCE[0]}")")" && pwd)"
MAP_FILE="${WORKSPACE}/mapas_auto/casa_tfg.yaml"

if [[ ! -f /opt/ros/humble/setup.bash ]]; then
    echo "ERROR: No se encuentra ROS 2 Humble en /opt/ros/humble." >&2
    exit 1
fi

source /opt/ros/humble/setup.bash

if [[ ! -f "${MAP_FILE}" ]]; then
    echo "ERROR: No se encuentra el mapa: ${MAP_FILE}" >&2
    exit 1
fi

if ! command -v colcon >/dev/null 2>&1; then
    echo "ERROR: No se encuentra colcon. Instala colcon y vuelve a intentarlo." >&2
    exit 1
fi

export TURTLEBOT3_MODEL=burger
export ROS_DOMAIN_ID="${TFG_ROS_DOMAIN_ID:-42}"

cd "${WORKSPACE}"

echo "Workspace: ${WORKSPACE}"
echo "Mapa: ${MAP_FILE}"
echo "ROS_DOMAIN_ID: ${ROS_DOMAIN_ID}"

active_nodes="$(ros2 node list)"
if grep -Eq '^/(gazebo|spawn_entity|map_server|amcl|nav2_container|nodo_bicho|detect_leg_clusters_python|joint_leg_tracker_python)(/|$)' <<< "${active_nodes}"; then
    echo "ERROR: Ya hay nodos de este escenario en ROS_DOMAIN_ID=${ROS_DOMAIN_ID}." >&2
    echo "Detén el launch anterior con Ctrl+C o usa otro dominio, por ejemplo:" >&2
    echo "  TFG_ROS_DOMAIN_ID=43 ./iniciar_tfg.sh" >&2
    exit 1
fi

echo "=== Compilando los paquetes del TFG ==="
colcon build --symlink-install
source "${WORKSPACE}/install/setup.bash"

if ! ros2 pkg prefix leg_detector >/dev/null 2>&1 ||
   ! ros2 pkg prefix turtlebot_bicho >/dev/null 2>&1; then
    echo "ERROR: No se encuentran leg_detector o turtlebot_bicho tras compilar." >&2
    exit 1
fi

echo "=== Lanzando Gazebo, Nav2, detección de piernas y RViz ==="
exec ros2 launch leg_detector turtlebot3_house_python_nav2.launch.py

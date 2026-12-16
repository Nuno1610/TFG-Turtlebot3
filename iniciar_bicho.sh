#!/usr/bin/env bash

set -e -o pipefail

WORKSPACE="$(cd -- "$(dirname -- "$(readlink -f -- "${BASH_SOURCE[0]}")")" && pwd)"

if [[ ! -f /opt/ros/humble/setup.bash ]]; then
    echo "ERROR: No se encuentra ROS 2 Humble en /opt/ros/humble." >&2
    exit 1
fi

source /opt/ros/humble/setup.bash

if [[ ! -f "${WORKSPACE}/install/setup.bash" ]]; then
    echo "ERROR: No se encuentra el overlay del workspace." >&2
    echo "Ejecuta primero ./iniciar_tfg.sh para compilar e iniciar la simulación." >&2
    exit 1
fi

source "${WORKSPACE}/install/setup.bash"

export ROS_DOMAIN_ID="${TFG_ROS_DOMAIN_ID:-42}"
export TURTLEBOT3_MODEL=burger

cd "${WORKSPACE}"

if ! ros2 pkg prefix turtlebot_bicho >/dev/null 2>&1; then
    echo "ERROR: No se encuentra el paquete turtlebot_bicho en el workspace." >&2
    echo "Compílalo con: colcon build --packages-select turtlebot_bicho --symlink-install" >&2
    exit 1
fi

active_nodes="$(ros2 node list)"
if ! grep -Fxq "/turtlebot3_diff_drive" <<< "${active_nodes}"; then
    echo "ERROR: No se detecta el robot en ROS_DOMAIN_ID=${ROS_DOMAIN_ID}." >&2
    echo "Inicia primero la simulación con ./iniciar_tfg.sh." >&2
    exit 1
fi

active_topics="$(ros2 topic list)"
if ! grep -Fxq "/scan" <<< "${active_topics}"; then
    echo "ERROR: No se encuentra /scan en ROS_DOMAIN_ID=${ROS_DOMAIN_ID}." >&2
    exit 1
fi

scan_info="$(ros2 topic info /scan)"
if ! grep -Eq '^Publisher count: [1-9][0-9]*$' <<< "${scan_info}"; then
    echo "ERROR: /scan no tiene ningún publicador en ROS_DOMAIN_ID=${ROS_DOMAIN_ID}." >&2
    echo "Comprueba que Gazebo y el sensor lidar estén iniciados." >&2
    exit 1
fi

if grep -Fxq "/nodo_bicho" <<< "${active_nodes}"; then
    echo "ERROR: Ya hay un nodo Bicho activo en ROS_DOMAIN_ID=${ROS_DOMAIN_ID}." >&2
    exit 1
fi

echo "Iniciando Bicho en ROS_DOMAIN_ID=${ROS_DOMAIN_ID}."
exec ros2 run turtlebot_bicho bicho

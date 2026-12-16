#!/usr/bin/env bash

set -e -o pipefail

WORKSPACE="$(cd -- "$(dirname -- "$(readlink -f -- "${BASH_SOURCE[0]}")")" && pwd)"
MAP_FILE="${WORKSPACE}/mapas_auto/casa_tfg.yaml"
HUNAV_WS="${HUNAV_WS:-${HOME}/hunav_ws}"

LAUNCH_BICHO=false
SKIP_BUILD=false
EXTRA_NODES=()

usage() {
    cat <<EOF
Uso: $(basename "$0") [opciones]

Opciones:
  --bicho            Lanza también 'ros2 run turtlebot_bicho bicho' en paralelo
  --node "PKG EXE"   Lanza un nodo extra (p. ej. --node "turtlebot_bicho bicho"), repetible
  --no-build         Omite 'colcon build' en ${WORKSPACE}
  -h, --help         Muestra esta ayuda

Variables de entorno:
  TFG_ROS_DOMAIN_ID  ROS_DOMAIN_ID a usar (por defecto: 42)
  HUNAV_WS           Ruta al workspace de hunav_sim (por defecto: ~/hunav_ws)
EOF
}

while [[ $# -gt 0 ]]; do
    case "$1" in
        --bicho)
            LAUNCH_BICHO=true
            shift
            ;;
        --node)
            if [[ -z "${2:-}" ]]; then
                echo "ERROR: --node requiere un argumento \"paquete ejecutable\"." >&2
                exit 1
            fi
            EXTRA_NODES+=("$2")
            shift 2
            ;;
        --no-build)
            SKIP_BUILD=true
            shift
            ;;
        -h|--help)
            usage
            exit 0
            ;;
        *)
            echo "ERROR: Opción desconocida: $1" >&2
            usage
            exit 1
            ;;
    esac
done

if [[ ! -f /opt/ros/humble/setup.bash ]]; then
    echo "ERROR: No se encuentra ROS 2 Humble en /opt/ros/humble." >&2
    exit 1
fi

source /opt/ros/humble/setup.bash

if [[ ! -f "${MAP_FILE}" ]]; then
    echo "ERROR: No se encuentra el mapa: ${MAP_FILE}" >&2
    exit 1
fi

if [[ ! -f "${HUNAV_WS}/install/setup.bash" ]]; then
    echo "ERROR: No se encuentra ${HUNAV_WS}/install/setup.bash." >&2
    echo "Compila primero hunav_ws (ver instrucciones):" >&2
    echo "  cd ${HUNAV_WS} && source ${WORKSPACE}/install/setup.bash && colcon build --symlink-install" >&2
    exit 1
fi

if ! command -v colcon >/dev/null 2>&1; then
    echo "ERROR: No se encuentra colcon. Instala colcon y vuelve a intentarlo." >&2
    exit 1
fi

export TURTLEBOT3_MODEL=burger
export ROS_DOMAIN_ID="${TFG_ROS_DOMAIN_ID:-42}"

cd "${WORKSPACE}"

echo "Workspace TFG: ${WORKSPACE}"
echo "Workspace HuNav: ${HUNAV_WS}"
echo "Mapa: ${MAP_FILE}"
echo "ROS_DOMAIN_ID: ${ROS_DOMAIN_ID}"

active_nodes="$(ros2 node list 2>/dev/null || true)"
if grep -Eq '^/(gazebo|spawn_entity|map_server|amcl|nav2_container|nodo_bicho|detect_leg_clusters_python|joint_leg_tracker_python|hunav_agent_manager|hunav_loader)(/|$)' <<< "${active_nodes}"; then
    echo "ERROR: Ya hay nodos de este escenario en ROS_DOMAIN_ID=${ROS_DOMAIN_ID}." >&2
    echo "Detén el launch anterior con Ctrl+C o usa otro dominio, por ejemplo:" >&2
    echo "  TFG_ROS_DOMAIN_ID=43 ./$(basename "$0")" >&2
    exit 1
fi

if [[ "${SKIP_BUILD}" == false ]]; then
    echo "=== Compilando los paquetes del TFG ==="
    colcon build --symlink-install
fi

source "${WORKSPACE}/install/setup.bash"
source "${HUNAV_WS}/install/setup.bash"

if ! ros2 pkg prefix leg_detector >/dev/null 2>&1 ||
   ! ros2 pkg prefix turtlebot_bicho >/dev/null 2>&1; then
    echo "ERROR: No se encuentran leg_detector o turtlebot_bicho tras hacer source." >&2
    exit 1
fi

if ! ros2 pkg prefix hunav_gazebo_wrapper >/dev/null 2>&1; then
    echo "ERROR: No se encuentra hunav_gazebo_wrapper en ${HUNAV_WS}." >&2
    exit 1
fi

PIDS=()
cleanup() {
    for pid in "${PIDS[@]}"; do
        if kill -0 "${pid}" 2>/dev/null; then
            kill "${pid}" 2>/dev/null || true
        fi
    done
}
trap cleanup EXIT INT TERM

if [[ "${LAUNCH_BICHO}" == true ]]; then
    echo "=== Lanzando nodo bicho (turtlebot_bicho/bicho) ==="
    ros2 run turtlebot_bicho bicho --ros-args -p use_sim_time:=true &
    PIDS+=($!)
fi

for node_spec in "${EXTRA_NODES[@]}"; do
    read -r pkg exe <<< "${node_spec}"
    if [[ -z "${pkg}" || -z "${exe}" ]]; then
        echo "ERROR: Formato inválido en --node '${node_spec}'. Usa \"paquete ejecutable\"." >&2
        exit 1
    fi
    echo "=== Lanzando nodo extra (${pkg}/${exe}) ==="
    ros2 run "${pkg}" "${exe}" --ros-args -p use_sim_time:=true &
    PIDS+=($!)
done

echo "=== Lanzando Gazebo + HuNavSim (personas), Nav2, detección de piernas y RViz ==="
ros2 launch hunav_gazebo_wrapper turtlebot3_house_hunav_nav2.launch.py

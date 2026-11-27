#!/bin/bash

cd ~/Desktop/TFG-Turtlebot3

source /opt/ros/humble/setup.bash
export TURTLEBOT3_MODEL=burger

echo "=== 1. Compilando el workspace ==="
colcon build
source install/setup.bash

echo "=== 2. Abriendo Terminal 1: Gazebo ==="
xterm -T "Gazebo" -e "bash -c 'source install/setup.bash; ros2 launch turtlebot3_gazebo turtlebot3_house.launch.py x_pose:=2.723843 y_pose:=4.717784; exec bash'" &
sleep 12

echo "=== 3. Abriendo Terminal 2: Cartographer (SLAM) ==="
xterm -T "SLAM Cartographer" -e "bash -c 'source install/setup.bash; ros2 launch turtlebot3_cartographer cartographer.launch.py use_sim_time:=True; exec bash'" &
sleep 4

echo "=== 4. Abriendo Terminal 3: RViz2 ==="
xterm -T "RViz Visualizacion" -e "bash -c 'source install/setup.bash; rviz2 -d \$(ros2 pkg prefix turtlebot3_cartographer)/share/turtlebot3_cartographer/rviz/tb3_cartographer.rviz; exec bash'" &
sleep 3

echo "=== 5. Abriendo Terminal 4: Nodo Bicho (Exclusiva) ==="
xterm -T "Nodo Bicho" -e "bash -c 'source install/setup.bash; sleep 3; ros2 run turtlebot_bicho bicho; exec bash'" &

echo "=== 6. Abriendo Terminal 5: Detector de piernas ==="
xterm -T "Detector de piernas" -e "bash -c 'source install/setup.bash; sleep 3; ros2 launch leg_detector leg_detection_pipeline.launch.py; exec bash'" &

echo "=== 7. Abriendo Terminal 6: Autosave de Mapas ==="
xterm -T "Autosave Mapas" -e "bash -c 'source install/setup.bash; mkdir -p ~/Desktop/TFG-Turtlebot3/mapas_auto; while true; do sleep 30; timestamp=\$(date +%Y%m%d_%H%M%S); ros2 run nav2_map_server map_saver_cli -f ~/Desktop/TFG-Turtlebot3/mapas_auto/mapa_\$timestamp; echo \"[AUTOSAVE] Mapa guardado como mapa_\$timestamp\"; done; exec bash'" &
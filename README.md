# TFG-Turtlebot3

## Detector de piernas (ROS 2 Humble)

El workspace incluye los paquetes `leg_detector`, `leg_detector_msgs` y
`turtlebot_bicho` en `src/`.
La simulación usa explícitamente el modelo TurtleBot3 Burger.
Los lanzamientos del TFG comparten la posición inicial x=2.723843, y=4.717784.
Los lanzamientos sin Nav2 usan `odom` como marco fijo para que el mapa local y
las detecciones no se desplacen con el robot; el lanzamiento Nav2 usa `map`.
Este último carga el mapa guardado en `mapas_auto/casa_tfg.yaml` y publica la
misma posición inicial en ese marco.
El tracker necesita además la librería Python `pykalman`; si no está instalada:

```bash
python3 -m pip install --user pykalman
```

Un solo comando compila y lanza Gazebo con el Burger, Nav2 con el mapa de la
casa, los nodos de detección y RViz con el panel estándar de Nav2 y
`Detected Legs`. Bicho no se inicia automáticamente:

```bash
cd ~/Desktop/TFG-Turtlebot3
./iniciar_tfg.sh
```

No ejecutes el pipeline por separado al usar este script; ya forma parte del
launch integrado. Nav2 queda disponible para controlar el robot. El script usa
el dominio ROS 42 para aislar este escenario de otros nodos ROS que puedan
estar activos. En otra terminal, usa `export ROS_DOMAIN_ID=42` antes de
consultar tópicos o nodos. Puedes elegir otro dominio con
`TFG_ROS_DOMAIN_ID=43 ./iniciar_tfg.sh`.

El nodo Bicho solo realiza evitación reactiva de obstáculos con el lidar; no
detecta ni publica personas. La detección y el seguimiento de personas los
realizan `detect_leg_clusters` y `joint_leg_tracker`.

Para iniciar Bicho por separado, abre otra terminal después de arrancar la
simulación y ejecuta:

```bash
cd ~/Desktop/TFG-Turtlebot3
./iniciar_bicho.sh
```

El script usa el mismo dominio ROS 42 por defecto. Si arrancaste la simulación
con otro dominio, indica el mismo al iniciar Bicho, por ejemplo:
`TFG_ROS_DOMAIN_ID=43 ./iniciar_bicho.sh`.

Si Gazebo y TurtleBot3 ya están funcionando, se puede lanzar solo el pipeline
desde el workspace:

```bash
cd ~/Desktop/TFG-Turtlebot3
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=42
source install/setup.bash
ros2 launch leg_detector leg_detection_pipeline.launch.py
```

La demostración basada en un bag usa por defecto
`~/rosbags/demo_stationary_simple_environment_ros2`; se puede seleccionar otro
bag ROS 2 con `bag_path:=/ruta/al/bag`.

Para iniciar la casa con Nav2 y el mapa guardado:

```bash
ros2 launch leg_detector turtlebot3_house_python_nav2.launch.py
```

Tópicos principales del detector:

- `/detected_leg_clusters`: clusters detectados como piernas.
- `/people_tracked`: personas seguidas.
- `/visualization_marker`: marcadores de piernas y personas para RViz.
- `/local_map`: mapa local de ocupación.
- `/inflated_human_scan`: escaneo con las personas infladas como obstáculos.

En la configuración Nav2 de RViz, `Leg Detections` muestra las detecciones
directas del clasificador, `Tracked Clusters` muestra objetos individuales
seguidos y `Tracked People` muestra personas formadas por el tracker. Este
último empareja clusters con confianza mínima de `0.75` y los convierte en
persona tras cinco escaneos consecutivos donde ambos estén detectados. No hace
falta que la persona recorra 0.5 m: las detecciones están en el marco `map`,
donde una persona quieta no acumula distancia. Las pistas se mantienen durante
pérdidas temporales de observación mediante el filtro de Kalman; con la
configuración Nav2 actual, pueden sobrevivir alrededor de 1.5 s sin una nueva
detección. Cada persona aparece con su identificador (`ID: n`) encima del
marcador; el mismo ID se publica en el mensaje `/people_tracked`.

`Leg Detections` representa solo los clusters del escaneo actual y puede
vaciarse entre escaneos. Para ver las posiciones suavizadas y mantenidas por el
tracker, usa `Tracked Clusters`.

El Random Forest publica clusters con probabilidad superior a `0.75` por
defecto. Así se descartan segmentos de pared que no se parecen suficientemente
a una pierna; el parámetro `detection_threshold` permite ajustar el compromiso
entre falsos positivos y detecciones perdidas.

Los 21 bags ROS 1 originales de `ros2_leg_detector/leg_detector/rosbag` se
convierten a bags ROS 2 en `~/rosbags/*_ros2`, sin modificar los originales.
Por ejemplo:

```bash
ros2 bag play ~/rosbags/demo_stationary_simple_environment_ros2
```

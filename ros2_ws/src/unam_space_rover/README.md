# UNAM SPACE — Simulación y Navegación Autónoma del Rover (ROS 2 Jazzy)

![ROS 2](https://img.shields.io/badge/ROS_2-Jazzy-22314E?logo=ros&logoColor=white)
![Gazebo](https://img.shields.io/badge/Gazebo-Harmonic-FF6600?logo=gazebo&logoColor=white)
![Ubuntu](https://img.shields.io/badge/Ubuntu-24.04_LTS-E95420?logo=ubuntu&logoColor=white)
![OpenCV](https://img.shields.io/badge/Vision-OpenCV-5C3EE8?logo=opencv&logoColor=white)

Paquete de ROS 2 para la simulación física, localización sin GPS, mapeo SLAM, visión por computadora y navegación autónoma del rover 6WD de **UNAM SPACE**, validado en un escenario lunar basado en el reglamento del **Torneo Mexicano de Robótica (TMR)**.

## Arquitectura del paquete

| Módulo | Archivos clave | Descripción |
| :--- | :--- | :--- |
| **Modelo 3D y sensores** | `urdf/unam_space_rover.urdf.xacro`, `urdf/gazebo_plugins.xacro` | Chasis 6WD rocker-bogie (`76 × 46 × 18 cm`, altura `48 cm`, huella `1.00 × 0.76 m`) con `DiffDrive`, LiDAR 2D GPU (`/scan`), IMU (`/imu`) y cámara RGB frontal (`640×480 @ 15 Hz`). |
| **Escenario lunar TMR** | `worlds/generar_arena_tmr.py`, `worlds/rover_arena.sdf` | Arena de `10 × 10 × 0.10 m` con textura procedural de regolito, paredes, rocas, montañas de arena, cráteres, muestras (rojo, azul, verde), contenedor, tablero y letrero `FIN`. |
| **Fusión sensorial (EKF)** | `config/ekf.yaml` | `robot_localization` fusionando velocidades lineales de `/odom` con orientación/giro de `/imu` para corregir deriva angular *skid-steer* (`/odometry/filtered` y TF `odom -> base_footprint`). |
| **Mapeo sin GPS (SLAM)** | `config/slam_params.yaml`, `maps/arena_tmr.*` | `slam_toolbox` asíncrono construyendo `/map` a `0.05 m/píxel` y publicando `map -> odom`. |
| **Navegación autónoma** | `config/nav2_params.yaml`, `config/costmap_params.yaml` | `Nav2` con `NavfnPlanner` (A*), `RegulatedPurePursuitController`, `collision_monitor` y mapas de costos con `inf_is_valid: true`. |
| **Visión y misión TMR** | `scripts/vision_tmr.py`, `scripts/mision_autonoma_tmr.py` | Detección OpenCV de rocas de colores y letrero `FIN`, proyección a `map` vía TF2, marcadores en RViz2 y exploración por sectores con retorno autónomo a `INICIO (0.0, 0.0)`. |

## Requisitos (Ubuntu 24.04 + ROS 2 Jazzy)

~~~bash
sudo apt update && sudo apt install -y \
  ros-jazzy-ros-gz \
  ros-jazzy-xacro \
  ros-jazzy-robot-localization \
  ros-jazzy-slam-toolbox \
  ros-jazzy-navigation2 \
  ros-jazzy-nav2-bringup \
  ros-jazzy-nav2-simple-commander \
  python3-opencv
~~~

## Instalación y compilación

~~~bash
# 1. Entra al workspace de ROS 2 dentro del repositorio clonado
cd UNAM-Space-Repository/ros2_ws

# 2. Regenera las rutas locales del escenario lunar para tu usuario
python3 src/unam_space_rover/worlds/generar_arena_tmr.py

# 3. Compila y carga el entorno
colcon build --symlink-install
source install/setup.bash
~~~

## Ejecución

### 1. Misión autónoma completa (un solo comando)
Levanta Gazebo, RViz2, EKF, SLAM, Nav2, visión OpenCV y el coordinador de misión (explora la arena, cataloga muestras, detecta visualmente el letrero `FIN` y regresa a `INICIO`):

~~~bash
ros2 launch unam_space_rover autonomy_tmr.launch.py
~~~

### 2. Navegación interactiva con `2D Goal Pose` (sin misión automática)

~~~bash
ros2 launch unam_space_rover autonomy_tmr.launch.py auto_mission:=false
~~~

### 3. Simulación base con control manual por teclado

~~~bash
ros2 launch unam_space_rover sim_rover.launch.py
# En otra terminal:
ros2 run teleop_twist_keyboard teleop_twist_keyboard
~~~

## Tópicos principales

| Tópico | Tipo | Función |
| :--- | :--- | :--- |
| `/scan` | `sensor_msgs/LaserScan` | Lecturas del LiDAR 2D |
| `/imu` | `sensor_msgs/Imu` | Orientación y velocidad angular |
| `/odom` | `nav_msgs/Odometry` | Odometría cruda de ruedas |
| `/odometry/filtered` | `nav_msgs/Odometry` | Odometría filtrada por EKF |
| `/map` | `nav_msgs/OccupancyGrid` | Mapa 2D generado por SLAM |
| `/plan` | `nav_msgs/Path` | Ruta global planificada por Nav2 |
| `/camera/image_raw` | `sensor_msgs/Image` | Video crudo de la cámara frontal |
| `/vision/debug_image` | `sensor_msgs/Image` | Video anotado con detecciones OpenCV |
| `/tmr/markers` | `visualization_msgs/MarkerArray` | Marcadores 3D de muestras y letrero `FIN` |
| `/tmr/fin_detected` | `std_msgs/Bool` | Confirmación visual del letrero `FIN` |

## Estructura del paquete

~~~text
unam_space_rover/
├── config/          # bridge.yaml, ekf.yaml, slam_params.yaml, nav2_params.yaml, costmap_params.yaml, rover.rviz
├── launch/          # sim_rover.launch.py, autonomy_tmr.launch.py
├── maps/            # arena_tmr.pgm, arena_tmr.yaml
├── scripts/         # vision_tmr.py, mision_tmr.py, mision_autonoma_tmr.py
├── urdf/            # unam_space_rover.urdf.xacro, gazebo_plugins.xacro
└── worlds/          # generar_arena_tmr.py, rover_arena.sdf, assets/
~~~

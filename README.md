# PortBot - Sistema Multirobot Cooperativo AMR-UAV

Workspace de ROS2 para el **Bloque Integrador 2026** (8° Semestre IRS).  
Escenario: Puerto marítimo autónomo sin GPS confiable a nivel terrestre.

**Socios formadores:** OMRON Automation y Nuclea Solutions

---

## Estructura del Workspace

```
port_bot_ws/
└── src/
    ├── port_bot_interfaces/     # Mensajes y servicios custom
    ├── port_bot_description/    # URDF del AMR (modelo 3D)
    ├── port_bot_kinematics/     # Modelo cinemático + controlador de movimiento
    ├── port_bot_odometry/       # Lectura de encoders, odometría, análisis de error
    ├── port_bot_perception/     # Procesamiento LiDAR y detección de obstáculos
    ├── port_bot_navigation/     # Navegación por waypoints y planificación básica
    ├── port_bot_fusion/         # Fusión sensorial (filtro complementario + EKF)
    └── port_bot_bringup/        # Launch files y configuración
```

## Requisitos

- **ROS2 Humble** (o superior)
- Python 3.10+
- `numpy`
- Paquetes de ROS2: `robot_state_publisher`, `joint_state_publisher`, `xacro`, `tf2_ros`

## Compilar

```bash
cd port_bot_ws
colcon build --symlink-install
source install/setup.bash
```

## Ejecutar

### Etapa 1 completa
```bash
ros2 launch port_bot_bringup stage1_bringup.launch.py
```

### Solo test de odometría
```bash
ros2 launch port_bot_bringup odometry_test.launch.py
```

### Solo test de navegación
```bash
ros2 launch port_bot_bringup navigation_test.launch.py
```

### Enviar un objetivo de navegación
```bash
ros2 topic pub /goal_pose geometry_msgs/msg/Pose2D "{x: 1.0, y: 0.5, theta: 0.0}" --once
```

## Tópicos Principales

| Tópico | Tipo | Descripción |
|--------|------|-------------|
| `/cmd_vel` | `geometry_msgs/Twist` | Comandos de velocidad al AMR |
| `/odom` | `nav_msgs/Odometry` | Odometría del modelo cinemático |
| `/odom/wheel` | `nav_msgs/Odometry` | Odometría de encoders |
| `/odom/fused` | `nav_msgs/Odometry` | Posición fusionada (odom + IMU) |
| `/scan` | `sensor_msgs/LaserScan` | Datos raw del LiDAR |
| `/scan/filtered` | `sensor_msgs/LaserScan` | LiDAR filtrado |
| `/obstacle/detected` | `std_msgs/Bool` | Flag de obstáculo detectado |
| `/target_pose` | `geometry_msgs/Pose2D` | Pose objetivo para el controlador |
| `/goal_pose` | `geometry_msgs/Pose2D` | Objetivo de alto nivel para el planner |
| `/nav/status` | `std_msgs/String` | Estado de la misión de navegación |

## Etapas del Proyecto

- [x] **Etapa 1:** Navegación básica con odometría y corrección de posición
- [ ] **Etapa 2:** Exploración aérea (UAV) + localización avanzada del AMR (EKF, SLAM)
- [ ] **Etapa 3:** Integración cooperativa AMR-UAV
- [ ] **Etapa 4:** Simulación robusta del escenario completo

## Equipo

| Rol | Responsabilidades |
|-----|-------------------|
| Líder de Control y Cinemática | Modelo cinemático, controlador de movimiento |
| Especialista en Odometría | Encoders, estimación de posición, análisis de error |
| Especialista en Percepción | LiDAR, detección de obstáculos, mapeo básico |
| Integrador de Software | ROS2, comunicación entre nodos, Kalman filter |
| Validación y Documentación | Métricas, trazabilidad, estándares industriales |

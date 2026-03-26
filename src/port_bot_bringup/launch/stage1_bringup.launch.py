"""
Stage 1 full bringup launch file.

Launches all nodes needed for basic AMR navigation:
- Robot description (URDF)
- Kinematic model
- Encoder reader + odometry
- LiDAR processing + obstacle detection
- Motion controller
- Waypoint navigator + basic planner
- Sensor fusion (complementary filter)
- Error analysis
"""

import os
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    bringup_dir = get_package_share_directory('port_bot_bringup')
    description_dir = get_package_share_directory('port_bot_description')

    params_file = os.path.join(bringup_dir, 'config', 'amr_params.yaml')

    description_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(description_dir, 'launch', 'description.launch.py')
        )
    )

    kinematic_model = Node(
        package='port_bot_kinematics',
        executable='kinematic_model',
        name='kinematic_model',
        parameters=[params_file],
        output='screen',
    )

    motion_controller = Node(
        package='port_bot_kinematics',
        executable='motion_controller',
        name='motion_controller',
        parameters=[params_file],
        output='screen',
    )

    encoder_reader = Node(
        package='port_bot_odometry',
        executable='encoder_reader',
        name='encoder_reader',
        parameters=[params_file],
        output='screen',
    )

    odometry_node = Node(
        package='port_bot_odometry',
        executable='odometry_node',
        name='odometry_node',
        parameters=[params_file],
        output='screen',
    )

    error_analysis = Node(
        package='port_bot_odometry',
        executable='error_analysis',
        name='error_analysis',
        parameters=[params_file],
        output='screen',
    )

    lidar_processor = Node(
        package='port_bot_perception',
        executable='lidar_processor',
        name='lidar_processor',
        parameters=[params_file],
        output='screen',
    )

    obstacle_detector = Node(
        package='port_bot_perception',
        executable='obstacle_detector',
        name='obstacle_detector',
        parameters=[params_file],
        output='screen',
    )

    waypoint_navigator = Node(
        package='port_bot_navigation',
        executable='waypoint_navigator',
        name='waypoint_navigator',
        parameters=[params_file],
        output='screen',
    )

    basic_planner = Node(
        package='port_bot_navigation',
        executable='basic_planner',
        name='basic_planner',
        parameters=[params_file],
        output='screen',
    )

    sensor_fusion = Node(
        package='port_bot_fusion',
        executable='sensor_fusion',
        name='sensor_fusion',
        parameters=[params_file],
        output='screen',
    )

    return LaunchDescription([
        description_launch,
        kinematic_model,
        motion_controller,
        encoder_reader,
        odometry_node,
        error_analysis,
        lidar_processor,
        obstacle_detector,
        waypoint_navigator,
        basic_planner,
        sensor_fusion,
    ])

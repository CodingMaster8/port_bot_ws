"""
Navigation test launch file.

Launches nodes for testing point-to-point navigation with obstacle detection.
"""

import os
from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    bringup_dir = get_package_share_directory('port_bot_bringup')
    params_file = os.path.join(bringup_dir, 'config', 'amr_params.yaml')

    return LaunchDescription([
        Node(
            package='port_bot_kinematics',
            executable='kinematic_model',
            name='kinematic_model',
            parameters=[params_file],
            output='screen',
        ),
        Node(
            package='port_bot_kinematics',
            executable='motion_controller',
            name='motion_controller',
            parameters=[params_file],
            output='screen',
        ),
        Node(
            package='port_bot_perception',
            executable='lidar_processor',
            name='lidar_processor',
            parameters=[params_file],
            output='screen',
        ),
        Node(
            package='port_bot_perception',
            executable='obstacle_detector',
            name='obstacle_detector',
            parameters=[params_file],
            output='screen',
        ),
        Node(
            package='port_bot_navigation',
            executable='waypoint_navigator',
            name='waypoint_navigator',
            parameters=[params_file],
            output='screen',
        ),
        Node(
            package='port_bot_navigation',
            executable='basic_planner',
            name='basic_planner',
            parameters=[params_file],
            output='screen',
        ),
    ])

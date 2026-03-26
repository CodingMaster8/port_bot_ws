"""
Odometry test launch file.

Launches only the nodes needed for odometry characterization:
- Encoder reader
- Odometry node
- Error analysis

Use this to test 1m linear and 360° rotation accuracy
as described in the Stage 1 roadmap.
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
            package='port_bot_odometry',
            executable='encoder_reader',
            name='encoder_reader',
            parameters=[params_file],
            output='screen',
        ),
        Node(
            package='port_bot_odometry',
            executable='odometry_node',
            name='odometry_node',
            parameters=[params_file],
            output='screen',
        ),
        Node(
            package='port_bot_odometry',
            executable='error_analysis',
            name='error_analysis',
            parameters=[params_file],
            output='screen',
        ),
    ])

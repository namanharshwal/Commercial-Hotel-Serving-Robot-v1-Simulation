# Commercial Hotel Serving Robot v1 — Autonomous Gazebo & ROS 2 Simulation
# Copyright (c) 2026 Naman Harshwal. All Rights Reserved.
# Lead Robotics, Software & Simulation Developer : Naman Harshwal <namanharshwal@gmail.com>
# Hardware, Mechanical Design & Roboroid Owner   : Rajkumar Rao
# License: Proprietary — All Rights Reserved (see LICENSE)

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration

def generate_launch_description():
    volume_arg = DeclareLaunchArgument(
        'volume',
        default_value='0.85',
        description='Default master volume (0.0 to 1.0)'
    )

    audio_node = Node(
        package='nammy_audio',
        executable='audio_player_node',
        name='audio_player_node',
        output='screen',
        parameters=[{
            'default_volume': LaunchConfiguration('volume'),
            'enable_tts': True
        }]
    )

    return LaunchDescription([
        volume_arg,
        audio_node
    ])

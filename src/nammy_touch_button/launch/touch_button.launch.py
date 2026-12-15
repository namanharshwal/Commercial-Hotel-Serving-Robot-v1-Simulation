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
    mode_arg = DeclareLaunchArgument(
        'mode',
        default_value='SERVICE_CALL',
        description='Operating mode: SERVICE_CALL, DOOR_RELEASE, EMERGENCY_STOP, DELIVERY_ACKNOWLEDGE'
    )

    touch_node = Node(
        package='nammy_touch_button',
        executable='touch_button_node',
        name='touch_button_node',
        output='screen',
        parameters=[{
            'mode': LaunchConfiguration('mode'),
            'long_press_sec': 1.5,
            'auto_audio_feedback': True,
            'auto_led_feedback': True,
        }]
    )

    return LaunchDescription([
        mode_arg,
        touch_node
    ])

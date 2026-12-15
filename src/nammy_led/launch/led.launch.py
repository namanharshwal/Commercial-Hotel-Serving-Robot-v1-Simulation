#!/usr/bin/env python3
# Commercial Hotel Serving Robot v1 — Autonomous Gazebo & ROS 2 Simulation
# Copyright (c) 2026 Naman Harshwal. All Rights Reserved.
# Lead Robotics, Software & Simulation Developer : Naman Harshwal <namanharshwal@gmail.com>
# Hardware, Mechanical Design & Roboroid Owner   : Rajkumar Rao
# License: Proprietary — All Rights Reserved (see LICENSE)
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('default_preset', default_value='STANDBY', description='Default optical signaling state'),
        Node(
            package='nammy_led',
            executable='led_controller_node',
            name='led_controller_node',
            output='screen',
            parameters=[{
                'enable_state_lighting': True,
                'default_preset': LaunchConfiguration('default_preset')
            }]
        )
    ])

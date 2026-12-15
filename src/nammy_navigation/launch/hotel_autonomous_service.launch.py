#!/usr/bin/env python3
# Commercial Hotel Serving Robot v1 — Autonomous Gazebo & ROS 2 Simulation
# Copyright (c) 2026 Naman Harshwal. All Rights Reserved.
# Lead Robotics, Software & Simulation Developer : Naman Harshwal <namanharshwal@gmail.com>
# Hardware, Mechanical Design & Roboroid Owner   : Rajkumar Rao
# License: Proprietary — All Rights Reserved (see LICENSE)
"""
Hotel Serving Robot (Nammy Robot) - Autonomous Mapping & Table Service Launcher
"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, TimerAction, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def generate_launch_description():
    mapping_pkg = get_package_share_directory('nammy_mapping')
    nav_pkg = get_package_share_directory('nammy_navigation')
    slam_pkg = get_package_share_directory('slam_toolbox')

    slam_params = os.path.join(mapping_pkg, 'config', 'slam_toolbox_sim_params.yaml')

    # 1. SLAM Toolbox Online Asynchronous Mapping Node with Autostart
    slam_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(slam_pkg, 'launch', 'online_async_launch.py')
        ),
        launch_arguments={
            'slam_params_file': slam_params,
            'use_sim_time': 'true',
            'autostart': 'true'
        }.items()
    )

    # 2. Autonomous Service Mission Controller (delayed 4.0s to allow SLAM initialization)
    service_mission_node = TimerAction(
        period=4.0,
        actions=[
            Node(
                package='nammy_navigation',
                executable='hotel_autonomous_service.py',
                name='hotel_autonomous_service',
                output='screen',
                parameters=[{'use_sim_time': True}]
            )
        ]
    )

    return LaunchDescription([
        slam_launch,
        service_mission_node
    ])

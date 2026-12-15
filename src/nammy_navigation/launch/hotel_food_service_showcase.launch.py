#!/usr/bin/env python3
# Commercial Hotel Serving Robot v1 — Autonomous Gazebo & ROS 2 Simulation
# Copyright (c) 2026 Naman Harshwal. All Rights Reserved.
# Lead Robotics, Software & Simulation Developer : Naman Harshwal <namanharshwal@gmail.com>
# Hardware, Mechanical Design & Roboroid Owner   : Rajkumar Rao
# License: Proprietary — All Rights Reserved (see LICENSE)
"""
=============================================================================
Nammy v1.1 - Full Multi-Task Realistic Food Service & Capabilities Showcase
=============================================================================
Launches complete Gazebo + AMCL + Nav2 + RViz2 stack alongside ALL subsystem nodes:
  - SimHotelVisionNode       (Live /camera/image_segmented + /vision/hotel_summary HUD)
  - SimUltrasonicBatteryNode (4x Simulated Ultrasonic sonar cones + 24V 30Ah LiFePO4 BatteryState)
  - SonarFusionNode          (Fused PointCloud2 obstacle cloud + safety interlock)
  - LEDControllerNode        (Industrial RGB LED signaling across service states)
  - TouchButtonNode          (Guest delivery acknowledge haptic feedback)
  - AudioPlayerNode          (Hospitality arrival chimes & concierge announcements)
  - HotelFoodServiceDirector (Dual-tray loaded food delivery, Kitchen Reload,
                              Corridor Obstacle Avoidance, Dish Bussing & Home Dock)
=============================================================================
"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    gazebo_pkg = get_package_share_directory('nammy_gazebo')
    nav_launch = os.path.join(gazebo_pkg, 'launch', 'hotel_nav.launch.py')

    auto_start_arg = DeclareLaunchArgument(
        'auto_start',
        default_value='true',
        description='Automatically run the complete multi-task kitchen -> tables -> bussing -> dock shift'
    )

    core_nav_stack = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(nav_launch),
        launch_arguments={
            'localization': 'amcl',
            'rviz': 'true',
        }.items()
    )

    subsystem_nodes = TimerAction(
        period=15.0,
        actions=[
            Node(
                package='nammy_camera',
                executable='sim_hotel_vision_node',
                name='sim_hotel_vision_node',
                output='screen',
                parameters=[{'use_sim_time': True}],
            ),
            Node(
                package='nammy_navigation',
                executable='sim_ultrasonic_battery_node.py',
                name='sim_ultrasonic_battery_node',
                output='screen',
                parameters=[{'use_sim_time': True}],
            ),
            Node(
                package='nammy_sonar',
                executable='sonar_fusion_node',
                name='sonar_fusion_node',
                output='screen',
                parameters=[{'use_sim_time': True}],
            ),
            Node(
                package='nammy_led',
                executable='led_controller_node',
                name='led_controller_node',
                output='screen',
                parameters=[{'direct_serial': False, 'use_sim_time': True}],
            ),
            Node(
                package='nammy_touch_button',
                executable='touch_button_node',
                name='touch_button_node',
                output='screen',
                remappings=[('nammy/led/command', 'nammy/led/command_raw')],
                parameters=[{
                    'mode': 'DELIVERY_ACKNOWLEDGE',
                    'auto_led_feedback': False,
                    'auto_audio_feedback': True,
                    'use_sim_time': True,
                }],
            ),
            Node(
                package='nammy_audio',
                executable='audio_player_node',
                name='audio_player_node',
                output='screen',
                parameters=[{'use_sim_time': True}],
            ),
        ]
    )

    food_director = TimerAction(
        period=18.0,
        actions=[
            Node(
                package='nammy_navigation',
                executable='hotel_food_service_director.py',
                name='hotel_food_service_director',
                output='screen',
                parameters=[{
                    'auto_start': LaunchConfiguration('auto_start'),
                    'initial_delay_sec': 5.0,
                }],
            )
        ]
    )

    return LaunchDescription([
        auto_start_arg,
        core_nav_stack,
        subsystem_nodes,
        food_director,
    ])

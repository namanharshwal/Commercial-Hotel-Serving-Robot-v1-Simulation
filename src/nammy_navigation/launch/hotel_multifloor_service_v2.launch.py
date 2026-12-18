#!/usr/bin/env python3
# Commercial Hotel Serving Robot v2 — Autonomous 5-Floor Gazebo & ROS 2 Simulation
# Copyright (c) 2026 Naman Harshwal. All Rights Reserved.
# Lead Robotics, Software & Simulation Developer : Naman Harshwal <namanharshwal@gmail.com>
# Hardware, Mechanical Design & Roboroid Owner   : Rajkumar Rao
# License: Proprietary — All Rights Reserved (see LICENSE)
"""
=============================================================================
Nammy v2 - 5-Floor Multipurpose Smart Hotel Full Service & Elevator Showcase
=============================================================================
Launches:
  - Grand Celeste v2 World + Panoramic 5-Floor Elevator + Multi-Map Nav2
  - Full Subsystem Telemetry (Vision, US-100 Sonar + LiFePO4 Battery,
    Sonar Fusion, LED Controller, Touch Confirm, Audio Concierge)
  - V2MultifloorServiceDirector (Complete 5-Floor Shift: F2 Dining -> F4 Suites
    Room Service & Bussing -> F3 Conference Hall A -> F5 Penthouse Sky Bar &
    Wellness Spa -> F1 VIP Suite 101 & Lobby Reception -> F2 Home Charging Dock)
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
    gazebo_pkg = get_package_share_directory("nammy_gazebo")
    nav_launch_v2 = os.path.join(gazebo_pkg, "launch", "hotel_nav_v2.launch.py")

    auto_start_arg = DeclareLaunchArgument(
        "auto_start",
        default_value="true",
        description="Automatically start the complete 5-floor multipurpose hotel shift",
    )
    rviz_arg = DeclareLaunchArgument("rviz", default_value="true", description="Launch RViz2 window")
    gui_arg = DeclareLaunchArgument("gui", default_value="true", description="Launch Gazebo GUI window")

    core_nav_stack = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(nav_launch_v2),
        launch_arguments={
            "rviz": LaunchConfiguration("rviz"),
            "gui": LaunchConfiguration("gui"),
        }.items(),
    )

    subsystem_nodes = TimerAction(
        period=15.0,
        actions=[
            Node(
                package="nammy_camera",
                executable="sim_hotel_vision_node",
                name="sim_hotel_vision_node",
                output="screen",
                parameters=[{"use_sim_time": True}],
            ),
            Node(
                package="nammy_navigation",
                executable="sim_ultrasonic_battery_node.py",
                name="sim_ultrasonic_battery_node",
                output="screen",
                parameters=[{"use_sim_time": True}],
            ),
            Node(
                package="nammy_sonar",
                executable="sonar_fusion_node",
                name="sonar_fusion_node",
                output="screen",
                parameters=[{"use_sim_time": True}],
            ),
            Node(
                package="nammy_led",
                executable="led_controller_node",
                name="led_controller_node",
                output="screen",
                parameters=[{"direct_serial": False, "use_sim_time": True}],
            ),
            Node(
                package="nammy_touch_button",
                executable="touch_button_node",
                name="touch_button_node",
                output="screen",
                remappings=[("nammy/led/command", "nammy/led/command_raw")],
                parameters=[
                    {
                        "mode": "DELIVERY_ACKNOWLEDGE",
                        "auto_led_feedback": False,
                        "auto_audio_feedback": True,
                        "use_sim_time": True,
                    }
                ],
            ),
            Node(
                package="nammy_audio",
                executable="audio_player_node",
                name="audio_player_node",
                output="screen",
                parameters=[{"use_sim_time": True}],
            ),
        ],
    )

    v2_director = TimerAction(
        period=18.0,
        actions=[
            Node(
                package="nammy_navigation",
                executable="v2_multifloor_service_director.py",
                name="v2_multifloor_service_director",
                output="screen",
                parameters=[
                    {
                        "use_sim_time": True,
                        "auto_start": LaunchConfiguration("auto_start"),
                        "initial_delay_sec": 5.0,
                    }
                ],
            )
        ],
    )

    return LaunchDescription(
        [
            auto_start_arg,
            rviz_arg,
            gui_arg,
            core_nav_stack,
            subsystem_nodes,
            v2_director,
        ]
    )

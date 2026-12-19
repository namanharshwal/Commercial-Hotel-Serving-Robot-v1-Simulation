#!/usr/bin/env python3
# Commercial Hotel Serving Robot v2 — Autonomous 5-Floor Gazebo & ROS 2 Simulation
# Copyright (c) 2026 Naman Harshwal. All Rights Reserved.
# Lead Robotics, Software & Simulation Developer : Naman Harshwal <namanharshwal@gmail.com>
# Hardware, Mechanical Design & Roboroid Owner   : Rajkumar Rao
# License: Proprietary — All Rights Reserved (see LICENSE)
"""
Grand Celeste Hotel v2 — Autonomous All-Floors SLAM Mapping Launch.

Starts:
  1. Gazebo Harmonic 5-Floor World + Panoramic Glass Elevator + EKF + Bridge
  2. Nav2 Navigation Stack (without static map_server/AMCL — SLAM owns map->odom)
  3. Live Vision AR Projection, Virtual Ultrasonic/Battery, Sonar Fusion, LED, Touch & Audio
  4. RViz2 mapping_v2.rviz (live growing SLAM map + colored frontiers + 3D AR camera frustum)
  5. V2MultiFloorSlamMapper (F2 -> F4 -> F3 -> F5 -> F1 -> F2 Home Charging Dock)
"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, SetParameter


def generate_launch_description():
    gazebo_pkg = get_package_share_directory("nammy_gazebo")
    nav_pkg = get_package_share_directory("nammy_navigation")
    nav2_pkg = get_package_share_directory("nav2_bringup")

    world_launch_v2 = os.path.join(gazebo_pkg, "launch", "hotel_world_v2.launch.py")
    nav2_params_file = os.path.join(nav_pkg, "config", "nav2_sim_v2_params.yaml")
    rviz_config_file = os.path.join(nav_pkg, "rviz", "mapping_v2.rviz")
    default_out_dir = os.path.join(os.path.expanduser("~"), "nammy_sim_maps", "v2_slam")

    auto_start_arg = DeclareLaunchArgument(
        "auto_start",
        default_value="false",
        description="Start autonomous 5-floor mapping automatically once ready",
    )
    rviz_arg = DeclareLaunchArgument("rviz", default_value="true", description="Launch RViz2 live SLAM window")
    gui_arg = DeclareLaunchArgument("gui", default_value="true", description="Launch Gazebo GUI window")
    out_dir_arg = DeclareLaunchArgument(
        "output_maps_dir",
        default_value=default_out_dir,
        description="Directory where floor_1..5_slam.{pgm,yaml} maps are saved",
    )
    floor_seq_arg = DeclareLaunchArgument(
        "floor_sequence",
        default_value="[2, 4, 3, 5, 1]",
        description="Python list of floors to map sequentially before returning to Floor 2 dock",
    )

    hotel_gazebo_v2 = GroupAction(
        scoped=True,
        actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(world_launch_v2),
                launch_arguments={
                    "rviz": "false",
                    "teleop": "false",
                    "use_ekf": "true",
                    "gui": LaunchConfiguration("gui"),
                }.items(),
            )
        ],
    )

    nav2_stack = TimerAction(
        period=14.0,
        actions=[
            GroupAction(
                scoped=True,
                actions=[
                    SetParameter(name="bond_timeout", value=45.0),
                    IncludeLaunchDescription(
                        PythonLaunchDescriptionSource(
                            os.path.join(nav2_pkg, "launch", "navigation_launch.py")
                        ),
                        launch_arguments={
                            "use_sim_time": "true",
                            "params_file": nav2_params_file,
                            "autostart": "true",
                        }.items(),
                    ),
                ],
            )
        ],
    )

    subsystem_nodes = TimerAction(
        period=13.0,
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

    rviz_node = TimerAction(
        period=11.0,
        actions=[
            Node(
                package="rviz2",
                executable="rviz2",
                name="rviz2_hotel_mapping_v2",
                output="screen",
                arguments=["-d", rviz_config_file],
                parameters=[{"use_sim_time": True}],
                condition=IfCondition(LaunchConfiguration("rviz")),
            )
        ],
    )

    mapper_node = TimerAction(
        period=8.0,
        actions=[
            Node(
                package="nammy_navigation",
                executable="v2_multifloor_slam_mapper.py",
                name="v2_multifloor_slam_mapper",
                output="screen",
                parameters=[
                    {
                        "use_sim_time": True,
                        "auto_start": LaunchConfiguration("auto_start"),
                        "initial_delay_sec": 3.0,
                        "output_maps_dir": LaunchConfiguration("output_maps_dir"),
                        "floor_sequence": LaunchConfiguration("floor_sequence"),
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
            out_dir_arg,
            floor_seq_arg,
            hotel_gazebo_v2,
            nav2_stack,
            rviz_node,
            subsystem_nodes,
            mapper_node,
        ]
    )

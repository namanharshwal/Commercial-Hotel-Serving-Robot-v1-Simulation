#!/usr/bin/env python3
# Commercial Hotel Serving Robot v1 — Autonomous Gazebo & ROS 2 Simulation
# Copyright (c) 2026 Naman Harshwal. All Rights Reserved.
# Lead Robotics, Software & Simulation Developer : Naman Harshwal <namanharshwal@gmail.com>
# Hardware, Mechanical Design & Roboroid Owner   : Rajkumar Rao
# License: Proprietary — All Rights Reserved (see LICENSE)
"""
=============================================================================
Nammy Robot v1.1 (1:1 CAD) - Gazebo Hotel Autonomous Whole-Room Mapping Launch
=============================================================================
Launches complete Phase 1 Autonomous SLAM Frontier Exploration in Gazebo:
  - Gazebo Harmonic Grand Celeste Hotel (Floor 2, v1.1 1:1 CAD Nammy Robot)
  - ROS-Gazebo Bridge + EKF (/odometry/filtered)
  - SLAM Toolbox Online Async Mapping (slam_toolbox_sim_params.yaml)
  - Nav2 Autonomous Navigation Stack (nav2_sim_params.yaml)
  - Autonomous Frontier Explorer (Yamauchi frontier mapping + return-to-dock + map_saver)
  - RViz2 Frontier & SLAM Visualization (exploration.rviz)
=============================================================================
"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch.conditions import IfCondition
from launch_ros.actions import Node, SetParameter


def generate_launch_description():
    gazebo_pkg = get_package_share_directory('nammy_gazebo')
    nav_pkg = get_package_share_directory('nav2_bringup')
    nav_cfg_pkg = get_package_share_directory('nammy_navigation')
    mapping_pkg = get_package_share_directory('nammy_mapping')
    exploration_pkg = get_package_share_directory('nammy_exploration')

    hotel_launch_path = os.path.join(gazebo_pkg, 'launch', 'hotel_world.launch.py')
    nav2_params_file = os.path.join(nav_cfg_pkg, 'config', 'nav2_sim_params.yaml')
    slam_params_file = os.path.join(mapping_pkg, 'config', 'slam_toolbox_sim_params.yaml')
    rviz_config_file = os.path.join(exploration_pkg, 'rviz', 'exploration.rviz')
    maps_dir = os.environ.get('NAMMY_SIM_MAPS_DIR', os.path.join(os.path.expanduser('~'), 'nammy_sim_maps'))
    os.makedirs(maps_dir, exist_ok=True)

    map_name_arg = DeclareLaunchArgument(
        'map_name',
        default_value='grand_celeste_hotel_f2',
        description='Map filename prefix to save upon whole-room exploration completion'
    )
    rviz_arg = DeclareLaunchArgument(
        'rviz',
        default_value='true',
        description='Launch RViz2 Frontier Exploration visualization'
    )
    return_home_arg = DeclareLaunchArgument(
        'return_home',
        default_value='true',
        description='Return autonomously to dock after full-room mapping completes'
    )

    # 1. Gazebo Harmonic + EKF + v1.1 CAD URDF (scoped so internal rviz:=false stays isolated)
    hotel_gazebo_sim = GroupAction(
        scoped=True,
        actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(hotel_launch_path),
                launch_arguments={
                    'rviz': 'false',
                    'teleop': 'false',
                    'use_ekf': 'true',
                }.items()
            )
        ]
    )

    # 2. SLAM Toolbox (Online Async)
    slam_stack = TimerAction(
        period=4.5,
        actions=[
            GroupAction(
                scoped=True,
                actions=[
                    IncludeLaunchDescription(
                        PythonLaunchDescriptionSource(
                            os.path.join(get_package_share_directory('slam_toolbox'), 'launch', 'online_async_launch.py')
                        ),
                        launch_arguments={
                            'slam_params_file': slam_params_file,
                            'use_sim_time': 'true',
                        }.items()
                    )
                ]
            )
        ]
    )

    # 3. Nav2 Navigation Stack
    nav2_stack = TimerAction(
        period=7.0,
        actions=[
            GroupAction(
                scoped=True,
                actions=[
                    SetParameter(name='bond_timeout', value=25.0),
                    IncludeLaunchDescription(
                        PythonLaunchDescriptionSource(
                            os.path.join(nav_pkg, 'launch', 'navigation_launch.py')
                        ),
                        launch_arguments={
                            'use_sim_time': 'true',
                            'params_file': nav2_params_file,
                            'autostart': 'true',
                        }.items()
                    )
                ]
            )
        ]
    )

    # 4. Autonomous Frontier Explorer (Whole-room SLAM mapper)
    frontier_node = TimerAction(
        period=12.0,
        actions=[
            Node(
                package='nammy_exploration',
                executable='frontier_explorer.py',
                name='frontier_explorer',
                output='screen',
                parameters=[{
                    'use_sim_time': True,
                    'auto_start': True,
                    'return_home_on_finish': LaunchConfiguration('return_home'),
                    'map_save_name': LaunchConfiguration('map_name'),
                    'map_save_dir': maps_dir,
                    'min_frontier_size': 12,
                    'robot_radius_cells': 9,
                    'min_goal_distance': 0.35,
                    'max_goal_distance': 20.0,
                    'blacklist_duration_sec': 300.0,
                }]
            )
        ]
    )

    # 5. RViz2 Exploration Interface
    rviz_node = TimerAction(
        period=9.0,
        actions=[
            Node(
                package='rviz2',
                executable='rviz2',
                name='rviz2_hotel_explore',
                output='screen',
                arguments=['-d', rviz_config_file],
                parameters=[{'use_sim_time': True}],
                condition=IfCondition(LaunchConfiguration('rviz'))
            )
        ]
    )

    return LaunchDescription([
        map_name_arg,
        rviz_arg,
        return_home_arg,
        hotel_gazebo_sim,
        slam_stack,
        nav2_stack,
        rviz_node,
        frontier_node,
    ])

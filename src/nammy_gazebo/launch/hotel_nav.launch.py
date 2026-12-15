#!/usr/bin/env python3
# Commercial Hotel Serving Robot v1 — Autonomous Gazebo & ROS 2 Simulation
# Copyright (c) 2026 Naman Harshwal. All Rights Reserved.
# Lead Robotics, Software & Simulation Developer : Naman Harshwal <namanharshwal@gmail.com>
# Hardware, Mechanical Design & Roboroid Owner   : Rajkumar Rao
# License: Proprietary — All Rights Reserved (see LICENSE)
"""
=============================================================================
Hotel Serving Robot (Nammy v1.1 CAD) - Autonomous Nav2 & Docking in Gazebo
=============================================================================
Author: Naman Harshwal <namanharshwal@gmail.com>
License: Proprietary - All Rights Reserved
Description:
  Orchestrates full autonomous SLAM / AMCL Navigation + Hotel Docking Server inside
  'The Grand Celeste' 6-Floor Luxury Hotel using the v1.1 1:1 CAD Robot URDF:
    - Gazebo Harmonic Simulator with Floor 2 Restaurant & Charging Dock
    - ROS-Gazebo Bridge + EKF (/odometry/filtered)
    - Localization: 'slam' (online SLAM Toolbox, default) or 'amcl' (map_server + AMCL)
    - Nav2 Autonomous Navigation Stack (robot_radius=0.36, inflation=0.55)
    - Hotel Docking & Service Station Server (/docking/station_marker, /hotel_service/table_markers)
    - RViz2 Navigation Interface (navigation.rviz with Camera & Docking station panels)
=============================================================================
"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch.conditions import IfCondition
from launch_ros.actions import Node, SetParameter


def generate_launch_description():
    gazebo_pkg = get_package_share_directory('nammy_gazebo')
    nav_pkg = get_package_share_directory('nammy_navigation')
    mapping_pkg = get_package_share_directory('nammy_mapping')
    nav2_pkg = get_package_share_directory('nav2_bringup')
    slam_pkg = get_package_share_directory('slam_toolbox')

    hotel_launch_path = os.path.join(gazebo_pkg, 'launch', 'hotel_world.launch.py')
    nav2_params_file = os.path.join(nav_pkg, 'config', 'nav2_sim_params.yaml')
    slam_params_file = os.path.join(mapping_pkg, 'config', 'slam_toolbox_sim_params.yaml')
    rviz_config_file = os.path.join(nav_pkg, 'rviz', 'navigation.rviz')
    default_map = os.path.join(gazebo_pkg, 'maps', 'grand_celeste_hotel_f2.yaml')

    localization_arg = DeclareLaunchArgument(
        'localization',
        default_value='slam',
        description='Localization backend: slam (online async mapping) or amcl (pre-built map)'
    )
    map_arg = DeclareLaunchArgument(
        'map',
        default_value=default_map,
        description='Map YAML path when localization:=amcl'
    )
    rviz_arg = DeclareLaunchArgument(
        'rviz',
        default_value='true',
        description='Launch RViz2 v1.1 Navigation UI with Camera & Docking panels'
    )

    # 1. Launch Gazebo Simulation + EKF + v1.1 1:1 CAD URDF (scoped so 'rviz:=false' stays local)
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

    # 2a. SLAM Toolbox (when localization == 'slam')
    slam_stack = TimerAction(
        period=4.5,
        actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(slam_pkg, 'launch', 'online_async_launch.py')
                ),
                launch_arguments={
                    'slam_params_file': slam_params_file,
                    'use_sim_time': 'true',
                    'autostart': 'true',
                }.items(),
                condition=IfCondition(PythonExpression(["'", LaunchConfiguration('localization'), "' == 'slam'"]))
            )
        ]
    )

    # 2b. Map Server + AMCL (when localization == 'amcl')
    map_server_node = TimerAction(
        period=4.5,
        actions=[
            Node(
                package='nav2_map_server',
                executable='map_server',
                name='map_server',
                output='screen',
                parameters=[{'yaml_filename': LaunchConfiguration('map'), 'use_sim_time': True}],
                condition=IfCondition(PythonExpression(["'", LaunchConfiguration('localization'), "' == 'amcl'"]))
            )
        ]
    )
    amcl_node = TimerAction(
        period=5.5,
        actions=[
            Node(
                package='nav2_amcl',
                executable='amcl',
                name='amcl',
                output='screen',
                parameters=[nav2_params_file, {'use_sim_time': True}],
                condition=IfCondition(PythonExpression(["'", LaunchConfiguration('localization'), "' == 'amcl'"]))
            )
        ]
    )
    lifecycle_loc_node = TimerAction(
        period=6.5,
        actions=[
            Node(
                package='nav2_lifecycle_manager',
                executable='lifecycle_manager',
                name='lifecycle_manager_localization',
                output='screen',
                parameters=[{
                    'use_sim_time': True,
                    'autostart': True,
                    'bond_timeout': 25.0,
                    'node_names': ['map_server', 'amcl']
                }],
                condition=IfCondition(PythonExpression(["'", LaunchConfiguration('localization'), "' == 'amcl'"]))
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
                            os.path.join(nav2_pkg, 'launch', 'navigation_launch.py')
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

    # 4. Hotel Docking & Table Service Server (v1)
    hotel_docking_node = TimerAction(
        period=8.5,
        actions=[
            Node(
                package='nammy_navigation',
                executable='hotel_docking_server.py',
                name='hotel_docking_server',
                output='screen',
                parameters=[{
                    'use_sim_time': True,
                    'dest_file': os.path.join(gazebo_pkg, 'maps', 'hotel_destinations_gazebo.json'),
                }]
            )
        ]
    )

    # 5. RViz2 Navigation Visualization Interface (v1.1 panels & footprints)
    rviz_node = TimerAction(
        period=9.0,
        actions=[
            Node(
                package='rviz2',
                executable='rviz2',
                name='rviz2_hotel_nav',
                output='screen',
                arguments=['-d', rviz_config_file],
                parameters=[{'use_sim_time': True}],
                condition=IfCondition(LaunchConfiguration('rviz'))
            )
        ]
    )

    return LaunchDescription([
        localization_arg,
        map_arg,
        rviz_arg,
        hotel_gazebo_sim,
        slam_stack,
        map_server_node,
        amcl_node,
        lifecycle_loc_node,
        nav2_stack,
        hotel_docking_node,
        rviz_node
    ])

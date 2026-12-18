#!/usr/bin/env python3
# Commercial Hotel Serving Robot v2 — Autonomous 5-Floor Gazebo & ROS 2 Simulation
# Copyright (c) 2026 Naman Harshwal. All Rights Reserved.
# Lead Robotics, Software & Simulation Developer : Naman Harshwal <namanharshwal@gmail.com>
# Hardware, Mechanical Design & Roboroid Owner   : Rajkumar Rao
# License: Proprietary — All Rights Reserved (see LICENSE)
"""
=============================================================================
Hotel Serving Robot (Nammy v2) - Multi-Floor Nav2 + Multi-Map Navigation
=============================================================================
Starts Grand Celeste v2 world, map_server (defaulting to Floor 2), AMCL,
Nav2 stack (`nav2_sim_v2_params.yaml`), v2_multimap_manager (runtime floor
switching via /map_server/load_map), and RViz2 multi-floor HUD.
=============================================================================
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
    rviz_config_file = os.path.join(nav_pkg, "rviz", "navigation_v2.rviz")
    default_maps_dir = os.path.join(gazebo_pkg, "maps", "v2")
    env_maps_dir = os.environ.get("NAMMY_SIM_MAPS_DIR", "")
    if env_maps_dir and os.path.isfile(os.path.join(env_maps_dir, "v2", "floor_2_dining.yaml")):
        default_maps_dir = os.path.join(env_maps_dir, "v2")
    default_map = os.path.join(default_maps_dir, "floor_2_dining.yaml")

    map_arg = DeclareLaunchArgument("map", default_value=default_map, description="Initial Floor 2 map YAML path")
    maps_dir_arg = DeclareLaunchArgument("maps_dir", default_value=default_maps_dir, description="Directory holding floor_1..5 YAML/PGMs")
    rviz_arg = DeclareLaunchArgument("rviz", default_value="true", description="Launch RViz2 Multi-Floor Navigation HUD")
    gui_arg = DeclareLaunchArgument("gui", default_value="true", description="Launch Gazebo GUI window (false = headless)")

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

    map_server_node = TimerAction(
        period=4.5,
        actions=[
            Node(
                package="nav2_map_server",
                executable="map_server",
                name="map_server",
                output="screen",
                parameters=[{"yaml_filename": LaunchConfiguration("map"), "use_sim_time": True}],
            )
        ],
    )

    amcl_node = TimerAction(
        period=5.5,
        actions=[
            Node(
                package="nav2_amcl",
                executable="amcl",
                name="amcl",
                output="screen",
                parameters=[nav2_params_file, {"use_sim_time": True}],
            )
        ],
    )

    lifecycle_loc_node = TimerAction(
        period=6.5,
        actions=[
            Node(
                package="nav2_lifecycle_manager",
                executable="lifecycle_manager",
                name="lifecycle_manager_localization",
                output="screen",
                parameters=[
                    {
                        "use_sim_time": True,
                        "autostart": True,
                        "bond_timeout": 25.0,
                        "node_names": ["map_server", "amcl"],
                    }
                ],
            )
        ],
    )

    nav2_stack = TimerAction(
        period=10.5,
        actions=[
            GroupAction(
                scoped=True,
                actions=[
                    SetParameter(name="bond_timeout", value=25.0),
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

    multimap_mgr_node = TimerAction(
        period=11.5,
        actions=[
            Node(
                package="nammy_navigation",
                executable="v2_multimap_manager.py",
                name="v2_multimap_manager",
                output="screen",
                parameters=[
                    {
                        "use_sim_time": True,
                        "maps_dir": LaunchConfiguration("maps_dir"),
                    }
                ],
            )
        ],
    )

    rviz_node = TimerAction(
        period=12.0,
        actions=[
            Node(
                package="rviz2",
                executable="rviz2",
                name="rviz2_hotel_nav_v2",
                output="screen",
                arguments=["-d", rviz_config_file],
                parameters=[{"use_sim_time": True}],
                condition=IfCondition(LaunchConfiguration("rviz")),
            )
        ],
    )

    return LaunchDescription(
        [
            map_arg,
            maps_dir_arg,
            rviz_arg,
            gui_arg,
            hotel_gazebo_v2,
            map_server_node,
            amcl_node,
            lifecycle_loc_node,
            nav2_stack,
            multimap_mgr_node,
            rviz_node,
        ]
    )

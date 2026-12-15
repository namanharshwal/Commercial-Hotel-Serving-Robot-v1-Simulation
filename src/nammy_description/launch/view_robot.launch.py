#!/usr/bin/env python3
# Commercial Hotel Serving Robot v1 — Autonomous Gazebo & ROS 2 Simulation
# Copyright (c) 2026 Naman Harshwal. All Rights Reserved.
# Lead Robotics, Software & Simulation Developer : Naman Harshwal <namanharshwal@gmail.com>
# Hardware, Mechanical Design & Roboroid Owner   : Rajkumar Rao
# License: Proprietary — All Rights Reserved (see LICENSE)
"""
Launch Nammy Production URDF in RViz2 at Real 1:1 Dimensions.

Launch arguments:
  mode:=auto|sim|live   (default: auto)
    - auto: checks if live robot_state_publisher is already running; uses 'live'
            if active so nothing collides, otherwise launches complete standalone 'sim'.
    - sim : launches robot_state_publisher + rviz_robot_simulator + rviz2.
    - live: launches rviz2 + dimension overlay markers alongside live robot hardware.
  use_gui:=false|true   (default: false)
    - true: launches joint_state_publisher_gui sliders (in sim mode).
  sim_scan:=true|false  (default: true)
    - publishes a simulated 360-deg room /scan in standalone sim mode.
"""

import os
import subprocess
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import xacro


def _robot_already_active() -> bool:
    try:
        res = subprocess.run(
            ['pgrep', '-f', '/robot_state_publisher'],
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
            check=False,
        )
        return res.returncode == 0
    except Exception:
        return False


def _launch_setup(context, *args, **kwargs):
    pkg_share = get_package_share_directory('nammy_description')
    xacro_file = os.path.join(pkg_share, 'urdf', 'nammy_robot.urdf.xacro')
    rviz_config_file = os.path.join(pkg_share, 'rviz', 'view_robot.rviz')

    robot_description_config = xacro.process_file(xacro_file)
    robot_description = {'robot_description': robot_description_config.toxml()}

    mode = LaunchConfiguration('mode').perform(context).strip().lower()
    use_gui = LaunchConfiguration('use_gui').perform(context).strip().lower() in ('true', '1', 'yes')
    sim_scan = LaunchConfiguration('sim_scan').perform(context).strip().lower() in ('true', '1', 'yes')

    if mode == 'auto':
        mode = 'live' if _robot_already_active() else 'sim'

    actions = []
    if mode == 'sim':
        actions.append(
            Node(
                package='robot_state_publisher',
                executable='robot_state_publisher',
                name='robot_state_publisher',
                output='screen',
                parameters=[robot_description],
            )
        )
        if use_gui:
            actions.append(
                Node(
                    package='joint_state_publisher_gui',
                    executable='joint_state_publisher_gui',
                    name='joint_state_publisher_gui',
                    output='screen',
                )
            )
        actions.append(
            Node(
                package='nammy_description',
                executable='rviz_robot_simulator.py',
                name='rviz_robot_simulator',
                output='screen',
                parameters=[{
                    'markers_only': False,
                    'publish_joint_states': (not use_gui),
                    'publish_sim_scan': sim_scan,
                    'wheel_radius': 0.050,
                    'wheel_separation': 0.380,
                }],
            )
        )
    else:
        actions.append(
            Node(
                package='nammy_description',
                executable='rviz_robot_simulator.py',
                name='rviz_dimension_overlay',
                output='screen',
                parameters=[{
                    'markers_only': True,
                }],
            )
        )

    actions.append(
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            output='screen',
            arguments=['-d', rviz_config_file] if os.path.exists(rviz_config_file) else [],
        )
    )
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('mode', default_value='auto', description='auto, sim, or live'),
        DeclareLaunchArgument('use_gui', default_value='false', description='Launch joint_state_publisher_gui in sim mode'),
        DeclareLaunchArgument('sim_scan', default_value='true', description='Publish simulated 360 LaserScan in sim mode'),
        OpaqueFunction(function=_launch_setup),
    ])

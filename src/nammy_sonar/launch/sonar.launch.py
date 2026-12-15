#!/usr/bin/env python3
# Commercial Hotel Serving Robot v1 — Autonomous Gazebo & ROS 2 Simulation
# Copyright (c) 2026 Naman Harshwal. All Rights Reserved.
# Lead Robotics, Software & Simulation Developer : Naman Harshwal <namanharshwal@gmail.com>
# Hardware, Mechanical Design & Roboroid Owner   : Rajkumar Rao
# License: Proprietary — All Rights Reserved (see LICENSE)
"""
Sonar Fusion Launch File for Nammy Robot.
"""

from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(
            package='nammy_sonar',
            executable='sonar_fusion_node',
            name='sonar_fusion_node',
            output='screen',
            parameters=[{
                'base_frame': 'base_link',
                'critical_stop_distance': 0.15,
                'max_detection_range': 3.50,
                'points_per_cone': 5
            }]
        )
    ])

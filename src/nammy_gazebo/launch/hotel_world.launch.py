#!/usr/bin/env python3
# Commercial Hotel Serving Robot v1 — Autonomous Gazebo & ROS 2 Simulation
# Copyright (c) 2026 Naman Harshwal. All Rights Reserved.
# Lead Robotics, Software & Simulation Developer : Naman Harshwal <namanharshwal@gmail.com>
# Hardware, Mechanical Design & Roboroid Owner   : Rajkumar Rao
# License: Proprietary — All Rights Reserved (see LICENSE)
"""
=============================================================================
Hotel Serving Robot (Nammy v1.1 CAD) - 6-Floor Luxury Hotel Gazebo Simulation
=============================================================================
Author: Naman Harshwal <namanharshwal@gmail.com>
License: Proprietary - All Rights Reserved
Description:
  Launches Gazebo Harmonic (GZ Sim) with 'The Grand Celeste' 6-floor modern
  luxury hotel and the v1.1 1:1 Real-Dimensions Humanoid Serving Robot URDF:
    - Overall Bounding Box: 0.806m (L) x 0.581m (W) x 1.626m (H)
    - Drive Track: 0.380m (left_wheel_joint / right_wheel_joint, r=0.050m)
    - Robot State Publisher (/robot_description, Transient Local)
    - ROS-Gazebo Bidirectional Bridge (/cmd_vel, /odom, /scan, /imu/data, /camera, /joint_states, /clock)
    - Robot Localization EKF (fuses /odom + /imu/data -> /odometry/filtered & odom->base_footprint TF)
    - 1:1 CAD Dimension Overlay Markers (/nammy/sim_dimensions)
    - RViz2 3D Visualization Window (v1.1 view_robot.rviz)
    - Interactive Keyboard Teleoperation Terminal (optional)
=============================================================================
"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, SetEnvironmentVariable, TimerAction, ExecuteProcess
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch.conditions import IfCondition
from launch_ros.actions import Node
import xacro


def generate_launch_description():
    gazebo_pkg = get_package_share_directory('nammy_gazebo')
    desc_pkg = get_package_share_directory('nammy_description')
    bringup_pkg = get_package_share_directory('nammy_bringup')
    ros_gz_sim_pkg = get_package_share_directory('ros_gz_sim')

    world_path = os.path.join(gazebo_pkg, 'worlds', 'grand_luxury_hotel.sdf')
    bridge_config_path = os.path.join(gazebo_pkg, 'config', 'ros_gz_bridge.yaml')
    ekf_params_path = os.path.join(bringup_pkg, 'config', 'ekf.yaml')
    default_rviz_config = os.path.join(desc_pkg, 'rviz', 'view_robot.rviz')
    xacro_file = os.path.join(desc_pkg, 'urdf', 'nammy_robot.urdf.xacro')

    # Process v1.1 CAD Xacro
    robot_description_xml = xacro.process_file(xacro_file).toxml()
    robot_description = {'robot_description': robot_description_xml}

    # Launch Arguments
    rviz_arg = DeclareLaunchArgument(
        'rviz',
        default_value='true',
        description='Launch RViz2 3D visualizer'
    )
    rviz_config_arg = DeclareLaunchArgument(
        'rviz_config',
        default_value=default_rviz_config,
        description='Path to RViz2 configuration file'
    )
    teleop_arg = DeclareLaunchArgument(
        'teleop',
        default_value='false',
        description='Launch keyboard teleop xterm window'
    )
    gui_arg = DeclareLaunchArgument(
        'gui',
        default_value='true',
        description='Launch Gazebo GUI interface'
    )
    use_ekf_arg = DeclareLaunchArgument(
        'use_ekf',
        default_value='true',
        description='Run robot_localization EKF node for /odometry/filtered and odom->base_footprint TF'
    )

    # Configure Resource Paths for Gazebo Harmonic
    desc_parent = os.path.join(desc_pkg, '..')
    gazebo_parent = os.path.join(gazebo_pkg, '..')
    workspace_src = os.path.dirname(os.path.dirname(os.path.dirname(gazebo_pkg)))
    gz_models_dir = os.path.expanduser('~/.gz/models')

    fuel_paths = ':'.join([
        os.path.join(gazebo_pkg, 'models'),
        gz_models_dir,
        os.path.expanduser('~/.gz/fuel/fuel.gazebosim.org'),
        os.path.expanduser('~/.gz/fuel/fuel.gazebosim.org/openrobotics/models'),
        os.path.expanduser('~/.gz/fuel/fuel.gazebosim.org/googleresearch/models'),
        os.path.expanduser('~/.gz/fuel/fuel.gazebosim.org/movai/models'),
        os.path.expanduser('~/.gz/fuel/fuel.gazebosim.org/cole/models'),
        os.path.expanduser('~/.gz/fuel/fuel.gazebosim.org/mingfei/models'),
        os.path.expanduser('~/.gz/fuel/fuel.gazebosim.org/mingfei/models/actor/1'),
    ])

    existing_gz_path = os.environ.get('GZ_SIM_RESOURCE_PATH', '')
    combined_gz_path = f"{fuel_paths}:{desc_pkg}:{desc_parent}:{gazebo_pkg}:{gazebo_parent}:{workspace_src}:{existing_gz_path}"

    set_gz_resource_path = SetEnvironmentVariable(
        name='GZ_SIM_RESOURCE_PATH',
        value=combined_gz_path
    )

    # Software rendering optimization (Mesa llvmpipe + Qt)
    set_lp_threads = SetEnvironmentVariable(name='LP_NUM_THREADS', value='4')
    set_qsg_loop = SetEnvironmentVariable(name='QSG_RENDER_LOOP', value='basic')
    set_gl_version = SetEnvironmentVariable(name='MESA_GL_VERSION_OVERRIDE', value='4.5')

    # 1. Robot State Publisher (v1.1 1:1 CAD URDF)
    robot_state_pub_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[robot_description, {'use_sim_time': True}]
    )

    # 2. Gazebo Harmonic World Launch (nammy_robot natively included on Floor 2 dock)
    gz_sim_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(ros_gz_sim_pkg, 'launch', 'gz_sim.launch.py')
        ),
        launch_arguments={
            'gz_args': f"-r -z 250 {world_path}"
        }.items()
    )

    # 3. ROS-Gazebo Bridge
    bridge_node = TimerAction(
        period=3.0,
        actions=[
            Node(
                package='ros_gz_bridge',
                executable='parameter_bridge',
                name='ros_gz_bridge',
                output='screen',
                parameters=[{'config_file': bridge_config_path}]
            )
        ]
    )

    # 4. EKF Sensor Fusion (odom + IMU -> /odometry/filtered & odom->base_footprint TF)
    # imu0_relative:=True zeros initial Gazebo world heading to match odom frame at spawn
    ekf_node = TimerAction(
        period=3.5,
        actions=[
            Node(
                package='robot_localization',
                executable='ekf_node',
                name='ekf_filter_node',
                output='screen',
                condition=IfCondition(LaunchConfiguration('use_ekf')),
                parameters=[
                    ekf_params_path,
                    {
                        'use_sim_time': True,
                        'imu0_relative': True,
                    }
                ]
            )
        ]
    )

    # 5. v1.1 CAD 1:1 Dimension Overlay Markers (/nammy/sim_dimensions)
    cad_overlay_node = TimerAction(
        period=4.0,
        actions=[
            Node(
                package='nammy_description',
                executable='rviz_robot_simulator.py',
                name='rviz_dimension_overlay',
                output='screen',
                parameters=[{
                    'markers_only': True,
                    'use_sim_time': True,
                }]
            )
        ]
    )

    # 6. RViz2 Visualizer
    rviz_node = TimerAction(
        period=4.5,
        actions=[
            Node(
                package='rviz2',
                executable='rviz2',
                name='rviz2_gazebo',
                output='screen',
                parameters=[{'use_sim_time': True}],
                arguments=['-d', LaunchConfiguration('rviz_config')],
                condition=IfCondition(LaunchConfiguration('rviz'))
            )
        ]
    )

    # 7. Interactive Keyboard Teleoperation Terminal (Optional)
    teleop_process = TimerAction(
        period=5.0,
        actions=[
            ExecuteProcess(
                cmd=[
                    'xterm',
                    '-title', 'Nammy v1.1 Hotel Robot Gazebo Teleop',
                    '-geometry', '76x26+20+40',
                    '-fa', 'Monospace',
                    '-fs', '11',
                    '-bg', '#121820',
                    '-fg', '#ffaa00',
                    '-e', 'bash', '-c',
                    '([ -f /opt/ros/jazzy/setup.bash ] && source /opt/ros/jazzy/setup.bash || source /opt/ros/humble/setup.bash); [ -f "$HOME/ros2_ws/src/Hotel_Serving_Robot/install/setup.bash" ] && source "$HOME/ros2_ws/src/Hotel_Serving_Robot/install/setup.bash"; export ROS_DOMAIN_ID=0 && ros2 run nammy_teleop teleop_keyboard; exec bash'
                ],
                condition=IfCondition(LaunchConfiguration('teleop')),
                output='screen'
            )
        ]
    )

    return LaunchDescription([
        set_gz_resource_path,
        set_lp_threads,
        set_qsg_loop,
        set_gl_version,
        rviz_arg,
        rviz_config_arg,
        teleop_arg,
        gui_arg,
        use_ekf_arg,
        robot_state_pub_node,
        gz_sim_launch,
        bridge_node,
        ekf_node,
        cad_overlay_node,
        rviz_node,
        teleop_process
    ])

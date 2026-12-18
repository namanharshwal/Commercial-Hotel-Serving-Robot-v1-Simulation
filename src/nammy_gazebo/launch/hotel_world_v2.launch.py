#!/usr/bin/env python3
# Commercial Hotel Serving Robot v2 — Autonomous 5-Floor Gazebo & ROS 2 Simulation
# Copyright (c) 2026 Naman Harshwal. All Rights Reserved.
# Lead Robotics, Software & Simulation Developer : Naman Harshwal <namanharshwal@gmail.com>
# Hardware, Mechanical Design & Roboroid Owner   : Rajkumar Rao
# License: Proprietary — All Rights Reserved (see LICENSE)
"""
=============================================================================
Hotel Serving Robot (Nammy v2) - 5-Floor Multipurpose Smart Hotel Simulation
=============================================================================
Launches Gazebo Harmonic with `grand_luxury_hotel_v2.sdf` (Floors 1-5 +
Panoramic Glass Elevator + Suites 101 & 401-404 + Conference Hall + Sky Lounge
& Spa) and bridges robot sensors/actuators plus all elevator joints.
V1 launch files remain completely untouched.
=============================================================================
"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    SetEnvironmentVariable,
    TimerAction,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
import xacro


def generate_launch_description():
    gazebo_pkg = get_package_share_directory("nammy_gazebo")
    desc_pkg = get_package_share_directory("nammy_description")
    bringup_pkg = get_package_share_directory("nammy_bringup")
    ros_gz_sim_pkg = get_package_share_directory("ros_gz_sim")

    world_path = os.path.join(gazebo_pkg, "worlds", "grand_luxury_hotel_v2.sdf")
    bridge_config_path = os.path.join(gazebo_pkg, "config", "ros_gz_bridge_v2.yaml")
    ekf_params_path = os.path.join(bringup_pkg, "config", "ekf.yaml")
    default_rviz_config = os.path.join(desc_pkg, "rviz", "view_robot.rviz")
    xacro_file = os.path.join(desc_pkg, "urdf", "nammy_robot.urdf.xacro")

    robot_description_xml = xacro.process_file(xacro_file).toxml()
    robot_description = {"robot_description": robot_description_xml}

    rviz_arg = DeclareLaunchArgument("rviz", default_value="true", description="Launch RViz2 3D visualizer")
    rviz_config_arg = DeclareLaunchArgument("rviz_config", default_value=default_rviz_config, description="RViz2 config path")
    teleop_arg = DeclareLaunchArgument("teleop", default_value="false", description="Launch keyboard teleop")
    gui_arg = DeclareLaunchArgument("gui", default_value="true", description="Launch Gazebo GUI window (false = headless -s)")
    use_ekf_arg = DeclareLaunchArgument("use_ekf", default_value="true", description="Launch robot_localization EKF")

    desc_parent = os.path.join(desc_pkg, "..")
    gazebo_parent = os.path.join(gazebo_pkg, "..")
    gz_models_dir = os.path.expanduser("~/.gz/models")

    fuel_paths = ":".join(
        [
            os.path.join(gazebo_pkg, "models"),
            gz_models_dir,
            os.path.expanduser("~/.gz/fuel/fuel.gazebosim.org"),
            os.path.expanduser("~/.gz/fuel/fuel.gazebosim.org/openrobotics/models"),
            os.path.expanduser("~/.gz/fuel/fuel.gazebosim.org/googleresearch/models"),
            os.path.expanduser("~/.gz/fuel/fuel.gazebosim.org/movai/models"),
            os.path.expanduser("~/.gz/fuel/fuel.gazebosim.org/cole/models"),
            os.path.expanduser("~/.gz/fuel/fuel.gazebosim.org/mingfei/models"),
            os.path.expanduser("~/.gz/fuel/fuel.gazebosim.org/mingfei/models/actor/1"),
        ]
    )

    existing_gz_path = os.environ.get("GZ_SIM_RESOURCE_PATH", "")
    combined_gz_path = f"{fuel_paths}:{desc_pkg}:{desc_parent}:{gazebo_pkg}:{gazebo_parent}:{existing_gz_path}"

    set_gz_resource_path = SetEnvironmentVariable(name="GZ_SIM_RESOURCE_PATH", value=combined_gz_path)
    set_lp_threads = SetEnvironmentVariable(name="LP_NUM_THREADS", value="2")
    set_qsg_loop = SetEnvironmentVariable(name="QSG_RENDER_LOOP", value="basic")
    set_gl_version = SetEnvironmentVariable(name="MESA_GL_VERSION_OVERRIDE", value="4.5")

    robot_state_pub_node = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher",
        output="screen",
        parameters=[robot_description, {"use_sim_time": True}],
    )

    gz_args_sub = PythonExpression(
        ["'-r -s -z 250 ", world_path, "' if '", LaunchConfiguration("gui"), "' == 'false' else '-r -z 250 ", world_path, "'"]
    )
    gz_sim_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(ros_gz_sim_pkg, "launch", "gz_sim.launch.py")),
        launch_arguments={"gz_args": gz_args_sub}.items(),
    )

    bridge_node = TimerAction(
        period=3.0,
        actions=[
            Node(
                package="ros_gz_bridge",
                executable="parameter_bridge",
                name="ros_gz_bridge_v2",
                output="screen",
                parameters=[{"config_file": bridge_config_path}],
            )
        ],
    )

    ekf_node = TimerAction(
        period=3.5,
        actions=[
            Node(
                package="robot_localization",
                executable="ekf_node",
                name="ekf_filter_node",
                output="screen",
                condition=IfCondition(LaunchConfiguration("use_ekf")),
                parameters=[ekf_params_path, {"use_sim_time": True, "imu0_relative": True}],
            )
        ],
    )

    cad_overlay_node = TimerAction(
        period=4.0,
        actions=[
            Node(
                package="nammy_description",
                executable="rviz_robot_simulator.py",
                name="rviz_dimension_overlay",
                output="screen",
                parameters=[{"markers_only": True, "use_sim_time": True}],
            )
        ],
    )

    elevator_ctrl_node = TimerAction(
        period=4.0,
        actions=[
            Node(
                package="nammy_navigation",
                executable="v2_elevator_controller.py",
                name="v2_elevator_controller",
                output="screen",
                parameters=[{"use_sim_time": True}],
            )
        ],
    )

    rviz_node = TimerAction(
        period=4.5,
        actions=[
            Node(
                package="rviz2",
                executable="rviz2",
                name="rviz2_gazebo_v2",
                output="screen",
                parameters=[{"use_sim_time": True}],
                arguments=["-d", LaunchConfiguration("rviz_config")],
                condition=IfCondition(LaunchConfiguration("rviz")),
            )
        ],
    )

    teleop_process = TimerAction(
        period=5.0,
        actions=[
            ExecuteProcess(
                cmd=[
                    "xterm",
                    "-title",
                    "Nammy v2 Hotel Robot Teleop",
                    "-geometry",
                    "76x26+20+40",
                    "-e",
                    "bash",
                    "-c",
                    "source /opt/ros/jazzy/setup.bash; source $HOME/ros2_ws/src/Hotel_Serving_Robot/install/setup.bash; ros2 run nammy_teleop teleop_keyboard; exec bash",
                ],
                condition=IfCondition(LaunchConfiguration("teleop")),
                output="screen",
            )
        ],
    )

    return LaunchDescription(
        [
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
            elevator_ctrl_node,
            rviz_node,
            teleop_process,
        ]
    )

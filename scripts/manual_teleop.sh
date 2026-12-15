#!/usr/bin/env bash
# Commercial Hotel Serving Robot v1 — Autonomous Gazebo & ROS 2 Simulation
# Copyright (c) 2026 Naman Harshwal. All Rights Reserved.
# Lead Robotics, Software & Simulation Developer : Naman Harshwal <namanharshwal@gmail.com>
# Hardware, Mechanical Design & Roboroid Owner   : Rajkumar Rao
# License: Proprietary — All Rights Reserved (see LICENSE)
#
# Launches ROS 2 keyboard teleoperation publishing /cmd_vel inside the Gazebo simulation.

set -euo pipefail
set +u
source /opt/ros/jazzy/setup.bash
if [ -f "${HOME}/ros2_ws/install/setup.bash" ]; then
    source "${HOME}/ros2_ws/install/setup.bash"
fi
set -u

echo "Starting Keyboard Teleoperation -> /cmd_vel (Simulation)"
exec ros2 run nammy_teleop teleop_keyboard

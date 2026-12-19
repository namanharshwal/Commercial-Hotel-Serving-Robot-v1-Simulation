#!/usr/bin/env bash
# Commercial Hotel Serving Robot v1 — Autonomous Gazebo & ROS 2 Simulation
# Copyright (c) 2026 Naman Harshwal. All Rights Reserved.
# Lead Robotics, Software & Simulation Developer : Naman Harshwal <namanharshwal@gmail.com>
# Hardware, Mechanical Design & Roboroid Owner   : Rajkumar Rao
# License: Proprietary — All Rights Reserved (see LICENSE)
#
# Offline verification suite validating package indexing, URDF Xacro compilation,
# launch parameter resolution, RViz2 C++ panel library, and static hygiene checks.

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"
WS_ROOT="${1:-${HOME}/ros2_ws}"

set +u
source /opt/ros/jazzy/setup.bash
source "${WS_ROOT}/install/setup.bash"
set -u

echo "[1/5] Running static security & copyright audit..."
python3 "${SCRIPT_DIR}/security_check.py"

echo "[2/5] Checking all 12 ROS 2 simulation packages are indexed..."
PKGS=$(ros2 pkg list)
for p in nammy_audio nammy_bringup nammy_camera nammy_description nammy_exploration \
         nammy_gazebo nammy_led nammy_mapping nammy_navigation nammy_sonar \
         nammy_teleop nammy_touch_button; do
    if ! echo "${PKGS}" | grep -qx "${p}"; then
        echo "[FAIL] Package missing from ROS index: ${p}"
        exit 1
    fi
    echo "  OK -> ${p}"
done

echo "[3/5] Validating 1:1 CAD URDF Xacro expansion..."
DESC_SHARE="$(ros2 pkg prefix nammy_description)/share/nammy_description"
xacro "${DESC_SHARE}/urdf/nammy_robot.urdf.xacro" > /tmp/nammy_urdf_check.xml
wc -c /tmp/nammy_urdf_check.xml
rm -f /tmp/nammy_urdf_check.xml

echo "[4/5] Verifying v1 & v2 launch descriptions (--show-args) and v2 multi-map assets..."
ros2 launch nammy_gazebo hotel_world.launch.py --show-args > /dev/null
ros2 launch nammy_gazebo hotel_explore.launch.py --show-args > /dev/null
ros2 launch nammy_gazebo hotel_nav.launch.py --show-args > /dev/null
ros2 launch nammy_navigation hotel_food_service_showcase.launch.py --show-args > /dev/null
ros2 launch nammy_gazebo hotel_world_v2.launch.py --show-args > /dev/null
ros2 launch nammy_gazebo hotel_nav_v2.launch.py --show-args > /dev/null
ros2 launch nammy_navigation hotel_multifloor_service_v2.launch.py --show-args > /dev/null
ros2 launch nammy_navigation hotel_multifloor_mapping_v2.launch.py --show-args > /dev/null
GZ_SHARE="$(ros2 pkg prefix nammy_gazebo)/share/nammy_gazebo"
for mf in floor_1_lobby.yaml floor_2_dining.yaml floor_3_conference.yaml floor_4_suites.yaml floor_5_skylounge.yaml multifloor_destinations_v2.json; do
    test -f "${GZ_SHARE}/maps/v2/${mf}"
done
for sf in floor_1_lobby_slam.yaml floor_2_dining_slam.yaml floor_3_conference_slam.yaml floor_4_suites_slam.yaml floor_5_skylounge_slam.yaml slam_mapping_report.json; do
    test -f "${GZ_SHARE}/maps/v2_slam/${sf}"
done
test -f "${GZ_SHARE}/models/hotel_panoramic_elevator/model.sdf"
echo "  All 8 v1/v2 launch files, 5 reference + 5 SLAM maps & panoramic elevator model verified."

echo "[5/5] Verifying compiled RViz2 C++ panel plugin library..."
NAV_LIB="$(ros2 pkg prefix nammy_navigation)/lib/libnammy_navigation_rviz_plugins.so"
test -f "${NAV_LIB}"
echo "  Found plugin library: ${NAV_LIB}"

echo "ALL SIMULATION VERIFICATION CHECKS PASSED!"

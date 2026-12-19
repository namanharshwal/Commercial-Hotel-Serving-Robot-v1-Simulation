#!/usr/bin/env bash
# Commercial Hotel Serving Robot v1 — Autonomous Gazebo & ROS 2 Simulation
# Copyright (c) 2026 Naman Harshwal. All Rights Reserved.
# Lead Robotics, Software & Simulation Developer : Naman Harshwal <namanharshwal@gmail.com>
# Hardware, Mechanical Design & Roboroid Owner   : Rajkumar Rao
# License: Proprietary — All Rights Reserved (see LICENSE)
#
# Full automated installer for fresh Ubuntu 24.04 LTS (Noble Numbat) systems
# (verified on 12th Gen Intel Core i5 / Mesa UHD & llvmpipe, 16 GB RAM).

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"
WS_ROOT="${HOME}/ros2_ws"

echo "========================================================================"
echo " Commercial Hotel Serving Robot v1 — Ubuntu 24.04 LTS Simulation Setup"
echo " Software Developer: Naman Harshwal | Hardware & Design: Rajkumar Rao"
echo "========================================================================"

if [[ -f /etc/os-release ]]; then
    . /etc/os-release
    if [[ "${VERSION_ID:-}" != "24.04" ]]; then
        echo "[WARN] Detected Ubuntu ${VERSION_ID:-unknown}. This script targets Ubuntu 24.04 LTS (Noble)."
    fi
fi

if [[ "${EUID}" -eq 0 ]]; then
    echo "[ERROR] Run this script as your normal user (sudo will be prompted cleanly for apt)."
    exit 1
fi

echo "[1/7] Ensuring UTF-8 locale and Ubuntu Universe repository..."
sudo apt-get update -qq
sudo apt-get install -y locales software-properties-common curl gnupg lsb-release git ca-certificates
sudo locale-gen en_US en_US.UTF-8
sudo update-locale LC_ALL=en_US.UTF-8 LANG=en_US.UTF-8
export LANG=en_US.UTF-8
sudo add-apt-repository -y universe

echo "[2/7] Configuring official ROS 2 Jazzy Jalisco APT repository..."
sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
    -o /usr/share/keyrings/ros-archive-keyring.gpg
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] \
http://packages.ros.org/ros2/ubuntu noble main" | sudo tee /etc/apt/sources.list.d/ros2.list > /dev/null
sudo apt-get update -qq

echo "[3/7] Installing ROS 2 Jazzy Desktop, Gazebo Harmonic, Nav2 & SLAM Toolbox..."
sudo apt-get install -y \
    build-essential cmake pkg-config \
    ros-jazzy-desktop \
    ros-jazzy-ros-gz \
    ros-jazzy-ros-gz-sim \
    ros-jazzy-ros-gz-bridge \
    ros-jazzy-ros-gz-image \
    ros-jazzy-ros-gz-interfaces \
    ros-jazzy-navigation2 \
    ros-jazzy-nav2-bringup \
    ros-jazzy-slam-toolbox \
    ros-jazzy-robot-localization \
    ros-jazzy-xacro \
    ros-jazzy-joint-state-publisher \
    ros-jazzy-joint-state-publisher-gui \
    ros-jazzy-cv-bridge \
    ros-jazzy-image-transport \
    ros-jazzy-teleop-twist-keyboard \
    ros-jazzy-rviz2 \
    ros-jazzy-rviz-common \
    ros-jazzy-rviz-default-plugins \
    python3-colcon-common-extensions \
    python3-rosdep \
    python3-vcstool \
    qtbase5-dev \
    libqt5widgets5t64 \
    mesa-utils \
    libgl1-mesa-dri \
    xterm \
    pulseaudio-utils

echo "[4/7] Installing Ubuntu Python simulation dependencies..."
sudo apt-get install -y \
    python3-numpy \
    python3-opencv \
    python3-yaml \
    python3-transforms3d \
    python3-scipy \
    python3-pyqt5 \
    python3-pil \
    python3-pygame \
    ros-jazzy-vision-msgs

echo "[5/7] Initializing rosdep and resolving package dependencies..."
if [[ ! -f /etc/ros/rosdep/sources.list.d/20-default.list ]]; then
    sudo rosdep init || true
fi
rosdep update --rosdistro jazzy || true

echo "[6/7] Pre-caching Gazebo Harmonic Hotel 3D Fuel environment models..."
bash "${SCRIPT_DIR}/download_gazebo_assets.sh"

echo "[7/7] Preparing ROS 2 workspace (${WS_ROOT}) and compiling all 12 packages..."
mkdir -p "${WS_ROOT}/src"
if [[ ! -e "${WS_ROOT}/src/Commercial-Hotel-Serving-Robot-v1-Simulation" ]]; then
    ln -s "${REPO_ROOT}" "${WS_ROOT}/src/Commercial-Hotel-Serving-Robot-v1-Simulation"
fi

set +u
source /opt/ros/jazzy/setup.bash
set -u

cd "${WS_ROOT}"
rosdep install --from-paths "${REPO_ROOT}/src" --ignore-src -r -y --rosdistro jazzy || true
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release

BASHRC_MARK="# >>> Commercial Hotel Serving Robot Simulation >>>"
if ! grep -q "${BASHRC_MARK}" "${HOME}/.bashrc"; then
    cat >> "${HOME}/.bashrc" << EOF

${BASHRC_MARK}
export ROS_DOMAIN_ID=\${ROS_DOMAIN_ID:-42}
export LP_NUM_THREADS=4
export QSG_RENDER_LOOP=basic
export MESA_GL_VERSION_OVERRIDE=4.5
export NAMMY_SIM_MAPS_DIR="${REPO_ROOT}/maps"
source /opt/ros/jazzy/setup.bash
if [ -f "${WS_ROOT}/install/setup.bash" ]; then
    source "${WS_ROOT}/install/setup.bash"
fi
# <<< Commercial Hotel Serving Robot Simulation <<<
EOF
fi

echo ""
echo "========================================================================"
echo " Setup Complete! Open a new terminal (or run: source ~/.bashrc)"
echo " Verify installation offline:"
echo "   bash ${SCRIPT_DIR}/verify_simulation.sh"
echo " Quick launch v2 5-floor autonomous SLAM mapping from zero:"
echo "   ros2 launch nammy_navigation hotel_multifloor_mapping_v2.launch.py auto_start:=true"
echo " Quick launch v2 5-floor multi-map & panoramic elevator shift:"
echo "   ros2 launch nammy_navigation hotel_multifloor_service_v2.launch.py"
echo " Quick launch v1 single-floor food service demo:"
echo "   ros2 launch nammy_navigation hotel_food_service_showcase.launch.py"
echo "========================================================================"

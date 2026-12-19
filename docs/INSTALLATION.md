<!--
  Commercial Hotel Serving Robot v1 — Autonomous Gazebo & ROS 2 Simulation
  Copyright (c) 2026 Naman Harshwal. All Rights Reserved.
  Lead Robotics, Software & Simulation Developer : Naman Harshwal <namanharshwal@gmail.com>
  Hardware, Mechanical Design & Roboroid Owner   : Rajkumar Rao
  License: Proprietary — All Rights Reserved (see LICENSE)
-->

<div align="center">

[← Repository Root](../README.md) · [Documentation Index](README.md) · [Architecture](ARCHITECTURE.md) · [Mathematics & Physics](MATHEMATICS_AND_PHYSICS.md) · [Real vs. Simulation](REAL_VS_SIMULATION.md)

</div>

---

# Complete Setup & Installation Guide (Ubuntu 24.04 LTS — Intel Core i5 Verified)

This guide walks you step-by-step from a **fresh Ubuntu 24.04 LTS (Noble Numbat) installation** on an Intel Core i5 (or any modern x86_64/ARM64 Ubuntu 24.04 PC) to running the full autonomous Gazebo Harmonic hotel food-service simulation cleanly.

---

## 1. Verified Reference System Profile

All simulation benchmarks, frame rates, SLAM maps, and launch timelines in this repository were built and verified on the following Ubuntu 24.04 system:

| Component | Verified Specification |
| :--- | :--- |
| **Operating System** | Ubuntu 24.04.4 LTS (`noble`, x86_64) |
| **Processor** | 12th Gen Intel Core i5-12450H (12 logical CPUs) or comparable i5/i7 |
| **Memory & Swap** | 16 GB RAM (15 GiB usable) + 8–13 GB Swap (recommended for parallel builds) |
| **Graphics** | Intel UHD Graphics / Mesa 25.2 (`llvmpipe` LLVM 20.1.2 OpenGL 4.5 fallback supported) |
| **ROS 2 Distribution** | ROS 2 **Jazzy Jalisco** (`ros-jazzy-desktop`) |
| **Simulator** | Gazebo **Harmonic** (`gz sim` 8.15.0) + `ros_gz_sim` / `ros_gz_bridge` |
| **Python** | Python 3.12.3 |
| **Disk Space Required** | ~18 GB free (`ROS 2 + Gazebo + Fuel Cache + Colcon Workspace`) |

---

## 2. Fresh Ubuntu 24.04 LTS Installation Checklist

If setting up a new system from scratch:

1. **Download Ubuntu 24.04.x LTS Desktop (64-bit AMD64)** from [ubuntu.com/download/desktop](https://ubuntu.com/download/desktop).
2. Flash a USB drive (>= 8 GB) using Rufus (Windows), balenaEtcher, or `Startup Disk Creator` (Linux).
3. Boot the target i5 PC from USB (`F12`/`F2`/`Del` BIOS boot menu) and select **Install Ubuntu** (`Interactive installation -> Default selection`).
4. **Disk Partitioning & Swap Recommendation:**
   - Allocate at least **60 GB** on SSD/NVMe for `/`.
   - Ensure at least **8 GB Swap** (Ubuntu's default swapfile can be resized to 8 GB cleanly after boot if needed so parallel `colcon build` + Gazebo + RViz2 never run out of RAM):
     ```bash
     sudo fallocate -l 8G /swapfile2 && sudo chmod 600 /swapfile2 && sudo mkswap /swapfile2 && sudo swapon /swapfile2
     echo '/swapfile2 none swap sw 0 0' | sudo tee -a /etc/fstab
     ```
5. After booting Ubuntu 24.04, update system packages and enable OpenGL Mesa drivers:
   ```bash
   sudo apt update && sudo apt upgrade -y
   sudo apt install -y build-essential git curl wget gnupg lsb-release \
       software-properties-common ca-certificates mesa-utils libgl1-mesa-dri xterm pulseaudio-utils
   ```
6. Verify OpenGL on your i5 system:
   ```bash
   glxinfo | grep -E "OpenGL vendor|OpenGL renderer|OpenGL version"
   ```

---

## 3. One-Command Automated Setup (Recommended)

Clone the repository and execute the automated Ubuntu 24.04 installer script:

```bash
git clone https://github.com/namanharshwal/Commercial-Hotel-Serving-Robot-v1-Simulation.git
cd Commercial-Hotel-Serving-Robot-v1-Simulation
bash scripts/install_ubuntu24_sim.sh
```

Then load the updated environment cleanly:

```bash
source ~/.bashrc
```

What `scripts/install_ubuntu24_sim.sh` automatically configures:
1. Configures `en_US.UTF-8` locale and Ubuntu `universe` apt repository.
2. Registers the official ROS 2 Jazzy Jalisco GPG key & APT repository.
3. Installs ROS 2 Jazzy Desktop, Gazebo Harmonic (`ros-jazzy-ros-gz*`), Nav2, SLAM Toolbox, Robot Localization (EKF), Xacro, `cv_bridge`, Qt5 widgets, and Ubuntu Python packages (`numpy`, `opencv`, `transforms3d`, `yaml`, `pygame`).
4. Initializes and updates `rosdep`.
5. Pre-downloads all 25 official Gazebo Fuel environment/furniture/actor models (`~/.gz/fuel`) via `scripts/download_gazebo_assets.sh`.
6. Symlinks the repo into `~/ros2_ws/src/`, compiles all 12 ROS 2 packages with `colcon build --symlink-install`, and exports Intel i5 OpenGL/Qt optimization variables in `~/.bashrc`.

---

## 4. Manual Step-by-Step Setup (Full Reference Commands)

If you prefer executing every setup command individually on Ubuntu 24.04:

### Step 4.1: Locale & ROS 2 Jazzy APT Repository

```bash
sudo apt update && sudo apt install -y locales curl gnupg lsb-release software-properties-common
sudo locale-gen en_US en_US.UTF-8
sudo update-locale LC_ALL=en_US.UTF-8 LANG=en_US.UTF-8
export LANG=en_US.UTF-8

sudo add-apt-repository -y universe
sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
    -o /usr/share/keyrings/ros-archive-keyring.gpg
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] \
http://packages.ros.org/ros2/ubuntu noble main" | sudo tee /etc/apt/sources.list.d/ros2.list > /dev/null
sudo apt update
```

### Step 4.2: Install ROS 2 Jazzy, Gazebo Harmonic, Nav2 & SLAM Stack

```bash
sudo apt install -y \
  build-essential cmake pkg-config git xterm pulseaudio-utils \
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
  qtbase5-dev libqt5widgets5t64 \
  mesa-utils libgl1-mesa-dri \
  python3-numpy python3-opencv python3-yaml python3-transforms3d python3-scipy python3-pyqt5 python3-pil python3-pygame \
  ros-jazzy-vision-msgs
```

### Step 4.3: Initialize `rosdep`

```bash
sudo rosdep init || true
rosdep update --rosdistro jazzy
```

### Step 4.4: Clone, Cache Fuel Assets & Build Workspace

```bash
mkdir -p ~/ros2_ws/src
cd ~/ros2_ws/src
git clone https://github.com/namanharshwal/Commercial-Hotel-Serving-Robot-v1-Simulation.git

# Pre-download all hotel world models cleanly from fuel.gazebosim.org
bash ~/ros2_ws/src/Commercial-Hotel-Serving-Robot-v1-Simulation/scripts/download_gazebo_assets.sh

# Resolve any remaining rosdep keys & compile all 12 packages
cd ~/ros2_ws
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -r -y --rosdistro jazzy
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
```

### Step 4.5: Configure Persistent Shell & Intel i5 Graphics Variables

Add these lines cleanly to `~/.bashrc`:

```bash
export ROS_DOMAIN_ID=42
export LP_NUM_THREADS=4
export QSG_RENDER_LOOP=basic
export MESA_GL_VERSION_OVERRIDE=4.5
export NAMMY_SIM_MAPS_DIR="${HOME}/ros2_ws/src/Commercial-Hotel-Serving-Robot-v1-Simulation/maps"
source /opt/ros/jazzy/setup.bash
source ~/ros2_ws/install/setup.bash
```

Apply immediately:

```bash
source ~/.bashrc
```

---

## 5. Offline Verification Suite

Before launching Gazebo GUI, verify all 12 ROS 2 packages, Xacro URDF generation, RViz2 C++ panel libraries, launch file arguments, and repository security hygiene:

```bash
cd ~/ros2_ws/src/Commercial-Hotel-Serving-Robot-v1-Simulation
bash scripts/verify_simulation.sh
```

Expected final output:
```text
ALL SECURITY, NO-HARDWARE, NO-HARDCODED-PATH & COPYRIGHT CHECKS PASSED CLEANLY!
ALL SIMULATION VERIFICATION CHECKS PASSED!
```

---

## 6. Running the Simulation Modes

### Mode v2-0 — Complete 5-Floor Autonomous SLAM Mapping From Zero
Launches Gazebo Harmonic v2, fresh per-floor `slam_toolbox` instances, Nav2, live AR vision, and `mapping_v2.rviz`; autonomously explores **F2 → F4 → F3 → F5 → F1**, saves 5 `.pgm/.yaml` occupancy maps (`~/nammy_sim_maps/v2_slam/`), rides the panoramic glass elevator between stories, and docks back on Floor 2 Home Charging Pad:

```bash
ros2 launch nammy_navigation hotel_multifloor_mapping_v2.launch.py auto_start:=true
```

### Mode v2-A — Complete 5-Floor Multi-Map & Panoramic Elevator Shift (Recommended Latest)
Launches Grand Celeste Hotel v2 (Floors 1–5 + panoramic glass elevator), live `/map_server/load_map` hot-swapping, Z-aware dual-tray tracking, 3D RViz2 AR camera projection (`navigation_v2.rviz`), and executes the full `F2 → F4 → F3 → F5 → F1 → F2 DOCK` autonomous shift:

```bash
ros2 launch nammy_navigation hotel_multifloor_service_v2.launch.py
```

Headless backend option (low-GPU / CI verification):
```bash
ros2 launch nammy_navigation hotel_multifloor_service_v2.launch.py gui:=false rviz:=false
```

### Mode v2-B — Interactive 5-Floor Navigation + Multi-Map Manager
Starts the 5-floor world, `v2_multimap_manager`, `v2_elevator_controller`, Nav2, and RViz2 AR HUD without auto-running the full shift:

```bash
ros2 launch nammy_gazebo hotel_nav_v2.launch.py
```

### Mode v2-C — 5-Floor World + Panoramic Elevator Only
```bash
ros2 launch nammy_gazebo hotel_world_v2.launch.py
```

### Mode A — v1 Automated Single-Floor Food Service Showcase
Launches Gazebo Harmonic, EKF, AMCL, Nav2, RViz2 (with live segmented vision & custom 360° Docking panels), Simulated Ultrasonic Proximity Array, Simulated 24V Battery, Audio/LED signaling, and runs the full multi-course kitchen → 6 dining tables → corridor cart detour → dish bussing → home charging cycle:

```bash
ros2 launch nammy_navigation hotel_food_service_showcase.launch.py
```

Run interactively without auto-start (control manually from the RViz2 **Docking Station** panel or `/nammy/goal_pose`):
```bash
ros2 launch nammy_navigation hotel_food_service_showcase.launch.py auto_start:=false
```

### Mode B — Autonomous Frontier SLAM Exploration (Phase 1 Mapping)
Explores all reachable frontiers across the enclosed 807.0 m² Floor-2 suite using Yamauchi frontier clustering + Ceres SLAM Toolbox, returns to Home Charging Dock, and saves `grand_celeste_hotel_f2.{yaml,pgm}`:

```bash
ros2 launch nammy_gazebo hotel_explore.launch.py
```

### Mode C — Interactive Navigation & Table Delivery (AMCL or Online SLAM)
Launch the hotel navigation environment with clickable table buttons (`dock`, `kitchen`, `table_1`–`table_6`) and 360° clock heading control:

```bash
# Pre-built map AMCL mode (default recommended)
ros2 launch nammy_gazebo hotel_nav.launch.py localization:=amcl

# Online SLAM localization mode
ros2 launch nammy_gazebo hotel_nav.launch.py localization:=slam
```

### Mode D — Sandbox Hotel World Only + Manual Keyboard Teleop
Launch Gazebo Harmonic + EKF + Bridge only, then drive with keyboard:

```bash
# Terminal 1
ros2 launch nammy_gazebo hotel_world.launch.py teleop:=false

# Terminal 2
bash ~/ros2_ws/src/Commercial-Hotel-Serving-Robot-v1-Simulation/scripts/manual_teleop.sh
```

### Mode E — 1:1 CAD Robot URDF Inspection in RViz2 Only
Inspect every link, wheel caster, dual tray height, and sensor coordinate frame without starting physics simulation:

```bash
ros2 launch nammy_description view_robot.launch.py
```

---

## 7. Intel Core i5 Optimization & Troubleshooting

| Symptom | Cause | Verified Fix |
| :--- | :--- | :--- |
| **Gazebo window black / crashes in VNC / software GL** | Qt/Mesa multi-threaded `llvmpipe` race or GL `< 4.5` | Ensure `export QSG_RENDER_LOOP=basic`, `export MESA_GL_VERSION_OVERRIDE=4.5`, and `export LP_NUM_THREADS=4` are active in `~/.bashrc`. |
| **First Gazebo launch hangs at black screen** | Gazebo downloading 25 Fuel environment/actor models synchronously | Wait cleanly once OR run `bash scripts/download_gazebo_assets.sh` in advance before starting Gazebo. |
| **Slow real-time factor (`< 15%`) on CPU-only laptop** | Background `sim_hotel_vision_node` + Gazebo camera rendering at full CPU load | Close unneeded browser/heavy apps; `sim_hotel_vision_node` already throttles inference to `~13 Hz` (`min_interval=0.075s`) cleanly for Intel i5 CPUs. |
| **`hotel_docking_server` misses `hotel_destinations_gazebo.json`** | Running without `colcon build` sourcing `nammy_gazebo` | Re-run `colcon build --symlink-install` and `source ~/ros2_ws/install/setup.bash`. |
| **Stale Gazebo processes left after Ctrl+C** | `gz sim` background server still bound | Clean cleanly with: `pkill -9 -f "gz sim|parameter_bridge|rviz2|nav2|slam_toolbox" || true` |

---

*Copyright (c) 2026 Naman Harshwal. All Rights Reserved. | Lead Software & Simulation Developer: Naman Harshwal | Hardware, Design Engineer & Roboroid Owner: Rajkumar Rao.*

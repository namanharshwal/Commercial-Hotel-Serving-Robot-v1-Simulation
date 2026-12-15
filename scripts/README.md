<!--
  Commercial Hotel Serving Robot v1 — Autonomous Gazebo & ROS 2 Simulation
  Copyright (c) 2026 Naman Harshwal. All Rights Reserved.
  Lead Robotics, Software & Simulation Developer : Naman Harshwal <namanharshwal@gmail.com>
  Hardware, Mechanical Design & Roboroid Owner   : Rajkumar Rao
  License: Proprietary — All Rights Reserved (see LICENSE)
-->

# Automation, Installation & Verification Scripts (`scripts/`)

Pure-simulation utility scripts enabling zero-guesswork setup, Fuel 3D asset caching, static hygiene verification, manual teleoperation, and offline sanity testing on **Ubuntu 24.04 LTS** workstations.

| Script | Role & Execution |
| :--- | :--- |
| **`install_ubuntu24_sim.sh`** | One-command setup from fresh Ubuntu 24.04 LTS: adds ROS 2 Jazzy repo, installs `ros-jazzy-desktop`, Gazebo Harmonic (`ros_gz`), Nav2, SLAM Toolbox, EKF, Qt5/Mesa Intel i5 tuning, caches Fuel models, builds workspace cleanly. Run: `bash scripts/install_ubuntu24_sim.sh` |
| **`download_gazebo_assets.sh`** | Pre-downloads all 24 official Gazebo Fuel models (`Apartment`, `Cafe table`, `VisitorChair`, actors, food props, charging station) into `~/.gz/fuel`. Run: `bash scripts/download_gazebo_assets.sh` |
| **`verify_simulation.sh`** | Confirms all 12 packages are indexed, expands `xacro` URDF cleanly, verifies launch `--show-args`, checks `libnammy_navigation_rviz_plugins.so`, and calls `security_check.py`. Run: `bash scripts/verify_simulation.sh` |
| **`security_check.py`** | Static repository scanner guaranteeing zero leaked secrets/PATs, zero hardcoded workstation `/home/<user>` paths, zero physical hardware configs, and 100% copyright/attribution headers. Run: `python3 scripts/security_check.py` |
| **`manual_teleop.sh`** | Sources ROS 2 + workspace cleanly and starts `ros2 run nammy_teleop teleop_keyboard` for manual Gazebo robot driving. Run: `bash scripts/manual_teleop.sh` |

---

*Copyright (c) 2026 Naman Harshwal. All Rights Reserved. | Hardware & Design Engineer / Roboroid Owner: Rajkumar Rao.*

<!--
  Commercial Hotel Serving Robot v1 — Autonomous Gazebo & ROS 2 Simulation
  Copyright (c) 2026 Naman Harshwal. All Rights Reserved.
  Lead Robotics, Software & Simulation Developer : Naman Harshwal <namanharshwal@gmail.com>
  Hardware, Mechanical Design & Roboroid Owner   : Rajkumar Rao
  License: Proprietary — All Rights Reserved (see LICENSE)
-->

<div align="center">

[← Repository Root](../README.md) · [Installation Guide](../docs/INSTALLATION.md) · [Documentation Index](../docs/README.md) · [Security Policy](../SECURITY.md)

</div>

---

# Automation, Setup & Verification Scripts (`scripts/`)

| Metadata | Specification |
| :--- | :--- |
| **Target OS** | Ubuntu 24.04 LTS (`noble`) — Intel Core i5 & compatible hosts |
| **Scope** | Automated provisioning, asset caching, offline verification, static hygiene audit & manual control |

---

## 1. Script Reference Matrix

| Script | Execution Command | Core Responsibility |
| :--- | :--- | :--- |
| [`install_ubuntu24_sim.sh`](install_ubuntu24_sim.sh) | `bash scripts/install_ubuntu24_sim.sh` | One-command setup: adds ROS 2 Jazzy repo, installs `ros-jazzy-desktop`, Gazebo Harmonic (`ros_gz`), Nav2, SLAM Toolbox, EKF, Qt5/Mesa Intel i5 tuning, caches Fuel assets & builds all 12 packages |
| [`download_gazebo_assets.sh`](download_gazebo_assets.sh) | `bash scripts/download_gazebo_assets.sh` | Pre-downloads all 25 official Gazebo Fuel models (`Apartment`, `Cafe table`, `VisitorChair`, `actor`, food props, charger) into `~/.gz/fuel` |
| [`verify_simulation.sh`](verify_simulation.sh) | `bash scripts/verify_simulation.sh` | Verifies all 12 packages are indexed, expands `xacro` URDF cleanly, validates all 8 v1/v2 launch `--show-args`, checks F1–F5 `maps/v2` + `maps/v2_slam`, panoramic elevator SDF, `libnammy_navigation_rviz_plugins.so`, and calls `security_check.py` |
| [`security_check.py`](security_check.py) | `python3 scripts/security_check.py` | Static repository auditor verifying zero leaked tokens/PATs, zero hardcoded workstation `/home/<user>` paths, zero physical hardware configurations, and full copyright attribution |
| [`manual_teleop.sh`](manual_teleop.sh) | `bash scripts/manual_teleop.sh` | Sources ROS 2 + workspace cleanly and starts `ros2 run nammy_teleop teleop_keyboard` for manual Gazebo driving |

---

## 2. Recommended Workflow on a Clean System

```mermaid
flowchart LR
    A["install_ubuntu24_sim.sh"] --> B["source ~/.bashrc"]
    B --> C["verify_simulation.sh"]
    C --> D["Launch Simulation Showcase or Teleop"]
```

---

<div align="center">

**Copyright © 2026 Naman Harshwal. All Rights Reserved.**  
*Software, Autonomy & Simulation Developer: **Naman Harshwal*** · *Hardware, Design Engineer & Owner of Roboroid: **Rajkumar Rao***

</div>

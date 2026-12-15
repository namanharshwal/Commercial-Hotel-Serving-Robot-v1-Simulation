<div align="center">

# Commercial Hotel Serving Robot v1 — Autonomous Gazebo & ROS 2 Simulation

**End-to-End Autonomous Hospitality Simulation: Whole-Room Frontier SLAM, Multi-Course Dual-Tray Food Delivery, Dynamic Obstacle Avoidance, Dish Bussing & Precision Auto-Docking**

[![Ubuntu](https://img.shields.io/badge/Ubuntu-24.04_LTS_(Noble)-E95420?logo=ubuntu&logoColor=white)](docs/INSTALLATION.md)
[![ROS 2](https://img.shields.io/badge/ROS_2-Jazzy_Jalisco-22314E?logo=ros&logoColor=white)](docs/INSTALLATION.md)
[![Gazebo](https://img.shields.io/badge/Gazebo-Harmonic_8.15-F58113?logo=gazebo&logoColor=white)](docs/ARCHITECTURE.md)
[![Intel Core i5 Verified](https://img.shields.io/badge/Verified-Intel_Core_i5_Ubuntu_24.04-0071C5?logo=intel&logoColor=white)](scripts/install_ubuntu24_sim.sh)
[![License](https://img.shields.io/badge/License-Proprietary_All_Rights_Reserved-111827)](LICENSE)
[![Security](https://img.shields.io/badge/Security-Hardened_%26_No_Hardware_Config-059669)](SECURITY.md)

</div>

---

## Live Simulation Demonstration

> Auto-playing full-shift highlight reel (**SLAM Mapping → Chef's Kitchen Pass Dual-Tray Load → Corridor Luggage Cart Yield & Detour → Multi-Table Delivery → Dish Bussing Return → 1.8 cm Home Charging Dock**).

<div align="center">
  <img src="docs/media/simulation_demo_preview.webp" alt="Commercial Hotel Serving Robot v1 Autonomous Simulation Highlight Demo" width="100%" />
</div>

### Full Narrated Simulation Video (No Ads · Pure Robot Simulation)
- **Watch / Download Full 720p Narrated Simulation Demo (`02:21`, `16.6 MB`, H.264 + AAC):**
  - Repository File: [`docs/media/nammy_simulation_demo.mp4`](docs/media/nammy_simulation_demo.mp4)
  - Direct Stream / Raw Download: [`nammy_simulation_demo.mp4` (Raw MP4)](https://github.com/namanharshwal/Commercial-Hotel-Serving-Robot-v1-Simulation/raw/main/docs/media/nammy_simulation_demo.mp4)

---

## Visual Simulation Walkthrough

| Phase | Simulated View & Verified Precision | Showcase |
| :--- | :--- | :---: |
| **1. Autonomous Room SLAM** | Explores **44 / 44** reachable frontiers across **807.0 m²** Floor-2 suite with **0 recoveries**; returns to dock at **2.6 cm / 2.0°** | ![Autonomous SLAM](docs/media/sim_01_slam.png) |
| **2. Chef Kitchen Dual-Tray Load** | Aligns within **7.9 cm** at Kitchen Pass; loads Course Batch 1 (`T1 Steak`, `T4 VIP Cloche`, `T2 Cappuccino`, `T3 Brunch`) across both trays | ![Kitchen Dual Tray Load](docs/media/sim_02_kitchen_load.png) |
| **3. Dynamic Cart Obstacle Yield** | Detects corridor luggage cart ahead via simulated LiDAR + ultrasonic cones (`EMERGENCY_STOP` yield → Nav2 costmap detour) | ![Luggage Cart Yield](docs/media/sim_03_luggage_avoidance.png) |
| **4. Table-to-Table Delivery** | Precision **4.3 – 7.9 cm** closed-loop table alignment handing off plated dishes onto **Tables 1–6** before seated guests | ![VIP Delivery](docs/media/sim_04_vip_delivery.png) |
| **5. Custom-Pin Dish Bussing** | Dispatched via `/nammy/goal_pose` (**5.9 cm**) to load cleared dish stack onto Lower Bussing Tray and offload onto Kitchen Sanitizing Mat (**5.3 cm**) | ![Dish Bussing](docs/media/sim_05_dish_bussing.png) |
| **6. Sub-2 cm Home Dock Lock** | Closed-loop dock engagement at **1.8 cm / 2.0°** (`Part-2: 2.6 cm / 1.9°`) entering simulated **24V smart charging** (`27.65V / +4.20A`) | ![Docked Charging](docs/media/sim_06_dock_charging.png) |

---

## System Credits, Ownership & Security Notice

- **Software, Autonomy, Navigation & Simulation Developer:** **Naman Harshwal** (`namanharshwal@gmail.com`) — *Lead & sole software developer of every ROS 2 node, simulation plugin, Gazebo world/food asset, navigation stack, vision/sonar simulator, RViz2 C++ UI panel, and documentation in this repository.*
- **Hardware & Mechanical Design Engineer / Owner of Roboroid Company & Robot Platform:** **Rajkumar Rao**
- **Strict License & Security Policy:**
  - Licensed strictly under **Proprietary Software License — All Rights Reserved** ([`LICENSE`](LICENSE), [`NOTICE`](NOTICE)). Every source file carries mandatory copyright and ownership attribution.
  - Strictly **simulation-only**: **Zero physical hardware configurations**, microcontroller firmware, real motor driver configs, or secret credentials exist anywhere in this repository ([`SECURITY.md`](SECURITY.md)).

---

## Core Simulation Capabilities

- **6-Floor Luxury Hotel Simulation (`nammy_gazebo`):** Enclosed **807.0 m²** Floor-2 restaurant suite with inward-oriented dining seating, seated guest actors, Chef's Kitchen Pass (`f2_kitchen_prep_counter`), and Home Charging Pad.
- **Photorealistic Dual-Tray Food Physics (`hotel_food_service_director.py`):** 9 custom SDF gourmet & hospitality models (`order_t1`–`order_t6`, `bussing_cleared_stack`, `kitchen_prep_counter`, `hotel_luggage_cart`) tracked on `upper_tray_link` (`z = 1.0620 m`) and `lower_tray_link` (`z = 0.7812 m`) at `50 Hz` via Gazebo `set_pose_vector`.
- **Whole-Room Frontier SLAM (`nammy_exploration` / `nammy_mapping`):** Automated Yamauchi frontier clustering paired with Ceres SLAM Toolbox (`grand_celeste_hotel_f2`).
- **Autonomous Nav2 + Closed-Loop Clock Alignment (`nammy_navigation`):** `AMCL` + `DWB` controller + `robot_localization` EKF (`/odom + /imu/data`) + closed-loop position/360° clock-heading alignment achieving `1.8 – 7.9 cm` arrival accuracy.
- **Multi-Subsystem Simulation Stack:**
  - `sim_hotel_vision_node`: Live `/camera/image_segmented` bounding boxes & `/vision/hotel_summary` JSON.
  - `sim_ultrasonic_battery_node` + `sonar_fusion_node`: 4-channel ultrasonic cone fusion (`/sonar/obstacle_cloud`) & virtual 24V 30Ah battery state (`/battery_state`).
  - `led_controller_node`, `touch_button_node`, `audio_player_node`: Multimodal signaling, delivery confirmation, and chime feedback.
- **Custom RViz2 C++/Qt5 Panels:** Always-visible full-room Floor-2 map alongside embedded `CameraPanel` and `DockingStationPanel` with interactive `360° ClockDirectionWidget`.

---

## Verified Shift Telemetry Summary

| Shift Stage | Target | Verified Log Error (Position / Yaw) | Notes |
| :--- | :--- | :--- | :--- |
| **Phase 1: Frontier SLAM** | Floor-2 Suite → `DOCK` | **2.6 cm · 2.0°** | `44 / 44` reachable frontiers, `0` recoveries, `807.0 m²` mapped |
| **Kitchen Batch 1** | `KITCHEN` | **7.9 cm · 2.2°** | Loads `T1`, `T4`, `T2`, `T3` across Upper & Lower Trays |
| **Table 1 Serve** | `TABLE_1` | **4.3 cm · 1.9°** | `T1 Steak Dinner` placed onto table |
| **Luggage Cart Yield** | Corridor (`T1 → T2`) | Dynamic `EMERGENCY_STOP` → Detour | Smooth Nav2 + ultrasonic avoidance → `T2 Cappuccino` served |
| **Table 4 Serve** | `TABLE_4` | **5.0 cm · 1.7°** | `T4 VIP Silver Cloche Feast` served |
| **Table 3 Serve** | `TABLE_3` | **4.9 cm · 1.6°** | `T3 Bagel Brunch & Soup` served |
| **Kitchen Batch 2 Reload** | `KITCHEN` | **5.4 cm · 2.0°** | Loads `T5 Salad & Carafe` + `T6 Gateau & Iced Tumblers` |
| **Table 5 & 6 Serves** | `TABLE_5` / `TABLE_6` | **7.0 cm · 2.1°** / **7.9 cm · 1.5°** | Completes South Banquet & Bistro Wing |
| **Custom-Pin Bussing** | `CUSTOM_PIN` → `KITCHEN` | **5.9 cm · 1.8°** → **5.3 cm · 1.1°** | Picks up `bussing_cleared_stack` → Sanitizing Mat dropoff |
| **Home Charging Dock** | `DOCK` | **1.8 cm · 2.0°** | `/battery_state`: `27.65 V`, `+4.20 A CHARGING` (`100% / 30.0 Ah`) |

---

## Quick Start — Ubuntu 24.04 LTS (Intel Core i5 & Compatible Systems)

> **Full Guide from Fresh OS Install:** See [**`docs/INSTALLATION.md`**](docs/INSTALLATION.md) for complete step-by-step commands starting from Ubuntu 24.04 USB installation, Intel Core i5 Mesa graphics configuration, ROS 2 Jazzy setup, Fuel model caching, and troubleshooting.

### 1. One-Command Automated Install & Build
On a fresh **Ubuntu 24.04 LTS** desktop:

```bash
sudo apt update && sudo apt install -y git curl
git clone https://github.com/namanharshwal/Commercial-Hotel-Serving-Robot-v1-Simulation.git
cd Commercial-Hotel-Serving-Robot-v1-Simulation
bash scripts/install_ubuntu24_sim.sh
source ~/.bashrc
```

### 2. Verify Installation & Security Audit

```bash
bash scripts/verify_simulation.sh
```

### 3. Launch Complete Simulation Showcase

```bash
# Full Multi-Task Food Service + Cart Avoidance + Bussing + Auto-Docking Showcase
ros2 launch nammy_navigation hotel_food_service_showcase.launch.py
```

Other Simulation Launch Modes:
```bash
# Autonomous Whole-Room Frontier SLAM Mapping
ros2 launch nammy_gazebo hotel_explore.launch.py

# Interactive Navigation + Custom RViz2 Docking & Food Panels (AMCL or SLAM)
ros2 launch nammy_gazebo hotel_nav.launch.py localization:=amcl

# Gazebo World Only + Manual Keyboard Teleop (separate terminal)
ros2 launch nammy_gazebo hotel_world.launch.py
bash scripts/manual_teleop.sh

# 1:1 CAD URDF Inspection Only in RViz2
ros2 launch nammy_description view_robot.launch.py
```

---

## Repository Layout

```text
Commercial-Hotel-Serving-Robot-v1-Simulation/
├── README.md                         # Main repository documentation & video demo
├── LICENSE                           # Proprietary All-Rights-Reserved License
├── NOTICE                            # Ownership & authorship record
├── SECURITY.md                       # Software security & zero-hardware-config policy
├── requirements.txt                  # Simulation Python dependency list
├── docs/
│   ├── INSTALLATION.md               # Fresh Ubuntu 24.04 -> full simulation setup manual
│   ├── ARCHITECTURE.md               # ROS 2 nodes, Gazebo world, URDF & topic reference
│   └── media/
│       ├── nammy_simulation_demo.mp4 # Clean narrated 720p simulation demonstration video
│       ├── simulation_demo_preview.webp # Auto-playing animated highlight reel
│       └── sim_01..06_*.png          # Verified simulation stage screenshots
├── maps/
│   ├── grand_celeste_hotel_f2.{pgm,yaml}
│   └── hotel_destinations_gazebo.json
├── scripts/
│   ├── install_ubuntu24_sim.sh       # Automated Ubuntu 24.04 + ROS 2 Jazzy + Gazebo setup
│   ├── download_gazebo_assets.sh     # Gazebo Fuel 3D hotel environment asset pre-loader
│   ├── verify_simulation.sh          # Offline colcon, URDF, plugin & security verifier
│   ├── security_check.py             # Static secret, path, hardware & copyright auditor
│   └── manual_teleop.sh              # Keyboard /cmd_vel simulation driving helper
└── src/
    ├── nammy_audio/                  # Simulated sound cues & announcement node
    ├── nammy_bringup/                # EKF & simulation parameter presets
    ├── nammy_camera/                 # OpenCV simulated hotel vision & summary node
    ├── nammy_description/            # 1:1 CAD URDF/Xacro & STL meshes
    ├── nammy_exploration/            # Yamauchi frontier explorer & SLAM params
    ├── nammy_gazebo/                 # Luxury hotel SDF world, gourmet models & launches
    ├── nammy_led/                    # Pure-simulation optical state signaling node
    ├── nammy_mapping/                # Ceres SLAM Toolbox simulation config & saver
    ├── nammy_navigation/             # Nav2 params, docking server, food director & RViz UI
    ├── nammy_sonar/                  # 4-cone ultrasonic fusion PointCloud2 node
    ├── nammy_teleop/                 # Keyboard teleoperation node
    └── nammy_touch_button/           # Simulated delivery acknowledge button node
```

---

<div align="center">

**Commercial Hotel Serving Robot v1 — Simulation Platform**  
Copyright © 2026 **Naman Harshwal**. All Rights Reserved.  
*Software, Autonomy & Simulation Developer: **Naman Harshwal*** · *Hardware, Design Engineer & Owner of Roboroid: **Rajkumar Rao***

</div>

<!--
  Commercial Hotel Serving Robot v1 — Autonomous Gazebo & ROS 2 Simulation
  Copyright (c) 2026 Naman Harshwal. All Rights Reserved.
  Lead Robotics, Software & Simulation Developer : Naman Harshwal <namanharshwal@gmail.com>
  Hardware, Mechanical Design & Roboroid Owner   : Rajkumar Rao
  License: Proprietary — All Rights Reserved (see LICENSE)
-->

<div align="center">

[← Repository Root](../README.md) · [Installation](INSTALLATION.md) · [Architecture](ARCHITECTURE.md) · [Mathematics & Physics](MATHEMATICS_AND_PHYSICS.md) · [Real vs. Simulation](REAL_VS_SIMULATION.md)

</div>

---

# Documentation Index (`docs/`)

| Metadata | Specification |
| :--- | :--- |
| **Directory Role** | Central technical manuals, math derivations, workflows & demonstration media |
| **Target Audience** | Zero-experience beginners, hospitality operators & autonomous robotics engineers |

Complete technical, mathematical, architectural, and beginner-friendly setup documentation for the **Commercial Hotel Serving Robot v1 Simulation Platform**.

---

## 1. Engineering Manuals

| Guide | Audience | Coverage |
| :--- | :---: | :--- |
| **[`INSTALLATION.md`](INSTALLATION.md)** | Beginners $\to$ Engineers | Fresh Ubuntu 24.04 LTS install, Intel Core i5 OpenGL tuning, ROS 2 Jazzy + Gazebo Harmonic setup, Fuel caching & troubleshooting |
| **[`REAL_VS_SIMULATION.md`](REAL_VS_SIMULATION.md)** | Complete Beginners | Plain-English guide to ROS 2, Gazebo, RViz2 & 12-subsystem conceptual parity between physical robot & digital twin |
| **[`MATHEMATICS_AND_PHYSICS.md`](MATHEMATICS_AND_PHYSICS.md)** | Engineers & Researchers | Full derivations & exact parameters: Kinematics, Stability, Quaternions, EKF, SLAM, Frontiers, DWB, Closed-Loop Align, Sonar & Vision |
| **[`HOTEL_SERVICE_WORKFLOWS.md`](HOTEL_SERVICE_WORKFLOWS.md)** | Hospitality & Operators | Step-by-step workflow of SLAM mapping, Kitchen loading, Cart avoidance, Tables 1–6 service, Dish Bussing & Home Charging |
| **[`MULTIFLOOR_AND_ELEVATOR_V2.md`](MULTIFLOOR_AND_ELEVATOR_V2.md)** | Engineers & Operators | v2 5-floor world, 25 stations, panoramic elevator PID & sill alignment, doorway guard, multi-map hot-swap & 3D AR vision |
| **[`ARCHITECTURE.md`](ARCHITECTURE.md)** | Robotics Developers | 12 ROS 2 package responsibilities, URDF sensor plugins, Mermaid dataflow diagram & ROS topic contracts |

---

## 2. Included Media (`docs/media/`)

| File | Format / Specs | Description |
| :--- | :---: | :--- |
| [`v2_mapping/mapping_v2_preview.webp`](media/v2_mapping/mapping_v2_preview.webp) | Animated WebP (`960×540`) | Auto-playing **v2 5-floor autonomous SLAM mapping** highlight reel |
| [`v2_mapping/nammy_v2_multifloor_mapping_demo.mp4`](media/v2_mapping/nammy_v2_multifloor_mapping_demo.mp4) | `1280×720`, `02:44`, H.264/AAC | Clean narrated **v2 all-floors SLAM mapping** showcase video (no ads or hardware configs) |
| `v2_mapping/map_01_*.png` – `v2_mapping/map_06_*.png` | `1280×720` PNG Captures | Verified v2 mapping stills: 5 saved `.pgm` grids, F2/F4/F5 SLAM, elevator ride & F2 Home Dock |
| [`v2/simulation_v2_preview.webp`](media/v2/simulation_v2_preview.webp) | Animated WebP (`960×540`) | Auto-playing **v2 5-floor** multi-map & elevator highlight reel embedded in root README |
| [`v2/nammy_v2_simulation_demo.mp4`](media/v2/nammy_v2_simulation_demo.mp4) | `1280×720`, `02:51`, H.264/AAC | Clean narrated **v2 pure-simulation** showcase video (no ads or hardware configs) |
| `v2/v2_sim_01_*.png` – `v2/v2_sim_06_*.png` | `1280×720` PNG Captures | Verified v2 stills: 5-floor maps, F2 dining, glass elevator ride, F3 conference, F5 penthouse & dock |
| [`simulation_demo_preview.webp`](media/simulation_demo_preview.webp) | Animated WebP | Preserved **v1** Floor-2 highlight reel (git tag `v1`) |
| [`nammy_simulation_demo.mp4`](media/nammy_simulation_demo.mp4) | `1280×720`, `02:21`, H.264/AAC | Preserved **v1** Floor-2 narrated simulation video (no ads or hardware configs) |
| `sim_01_slam.png` – `sim_06_dock_charging.png` | PNG Captures | Preserved **v1** captures covering SLAM, Kitchen loading, Cart detour, Table serving, Bussing & Dock charge |

---

<div align="center">

**Copyright © 2026 Naman Harshwal. All Rights Reserved.**  
*Software, Autonomy & Simulation Developer: **Naman Harshwal*** · *Hardware, Design Engineer & Owner of Roboroid: **Rajkumar Rao***

</div>

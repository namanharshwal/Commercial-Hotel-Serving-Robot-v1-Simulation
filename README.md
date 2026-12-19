<!--
  Commercial Hotel Serving Robot v2 — Autonomous 5-Floor Gazebo & ROS 2 Simulation
  Copyright (c) 2026 Naman Harshwal. All Rights Reserved.
  Lead Robotics, Software & Simulation Developer : Naman Harshwal <namanharshwal@gmail.com>
  Hardware, Mechanical Design & Roboroid Owner   : Rajkumar Rao
  License: Proprietary — All Rights Reserved (see LICENSE)
-->

<div align="center">

# Commercial Hotel Serving Robot v2 — 5-Floor Autonomous Gazebo & ROS 2 Simulation

**Enterprise Multi-Floor Digital Twin & Panoramic Elevator Hospitality Reference Platform**  
*5 Unique Hotel Floors · 25 Mapped Stations · Live Multi-Map Hot-Swap · ±2.5 mm Glass Elevator Leveling · 3D RViz2 AR Camera Projection · Z-Aware Dual-Tray Physics*

[![Ubuntu](https://img.shields.io/badge/Ubuntu-24.04_LTS_(Noble)-E95420?logo=ubuntu&logoColor=white)](docs/INSTALLATION.md)
[![ROS 2](https://img.shields.io/badge/ROS_2-Jazzy_Jalisco-22314E?logo=ros&logoColor=white)](docs/INSTALLATION.md)
[![Gazebo](https://img.shields.io/badge/Gazebo-Harmonic_8.15-F58113?logo=gazebo&logoColor=white)](docs/ARCHITECTURE.md)
[![Multi-Floor v2](https://img.shields.io/badge/Version-v2.0_Multi--Floor_(v1_tagged)-0891B2)](docs/MULTIFLOOR_AND_ELEVATOR_V2.md)
[![License](https://img.shields.io/badge/License-Proprietary_All_Rights_Reserved-111827)](LICENSE)
[![Security](https://img.shields.io/badge/Security-Simulation_Only_%7C_No_Hardware_Config-059669)](SECURITY.md)

<br/>

[v2 Demo](#live-v2-multi-floor-simulation-demonstration) · [v1 → v2 Upgrades](#whats-new-in-v2-vs-v1-tag-v1) · [Architecture](#system-architecture--multi-floor-flow) · [5-Floor Map Index](#five-floor-hotel-world--25-mapped-stations) · [Beginner Guide](#track-a--beginners-guide-zero-robotics-background) · [Real vs. Sim](#track-b--physical-robot-vs-simulation-digital-twin) · [Physics & Math](#track-c--physics-kinematics--mathematical-foundations) · [Quick Start](#ubuntu-2404-deployment--launch-modes)

</div>

---

## Executive Specification Summary

| Platform Parameter | Verified Value / Specification | Verification Source |
| :--- | :--- | :--- |
| **Target Environment** | Ubuntu **24.04 LTS** · ROS 2 **Jazzy** · Gazebo **Harmonic** (`200 Hz` physics) | Verified on Intel Core i5 workstation |
| **Building Footprint (v2)** | **5 unique floors** (`F1` `+0.120 m` to `F5` `+14.125 m`) · **25 mapped stations** | [`maps/v2/multifloor_destinations_v2.json`](maps/v2/multifloor_destinations_v2.json) |
| **Unified Multi-Map Frame** | `720 × 560 px @ 0.050 m/px` (`36 × 28 m`) · `origin: [-10.0, -11.0, 0.0]` | [`tools/generate_v2_floor_maps.py`](tools/generate_v2_floor_maps.py) |
| **Panoramic Glass Elevator** | `effort = 40000` · `damping = 250` · PID `(200k, 150k, 7k)` · **±2.5 mm** settle | [`hotel_panoramic_elevator/model.sdf`](src/nammy_gazebo/models/hotel_panoramic_elevator/model.sdf) |
| **Elevator Shift Performance** | **F2 → F4 → F3 → F5 → F1 → F2 DOCK** · **20 / 20 ops** on Attempt 1/3 · **0 stalls** | [`v2_multifloor_service_director.py`](src/nammy_navigation/scripts/v2_multifloor_service_director.py) |
| **3D AR Vision Projection** | Live `/vision/projected_markers`, `/vision/projected_points`, `/vision/projected_image_cloud` | [`sim_hotel_vision_node.py`](src/nammy_camera/nammy_camera/sim_hotel_vision_node.py) |
| **1:1 Robot Envelope & Mass** | $0.806\times0.581\times1.626\ \text{m}$ · $m = 57.93\ \text{kg}$ · $L = 0.380\ \text{m}$ · $R = 0.050\ \text{m}$ | [`nammy_robot.urdf.xacro`](src/nammy_description/urdf/nammy_robot.urdf.xacro) |
| **v1 Single-Floor Baseline** | Preserved intact at git tag **`v1`** (`44/44` frontiers, `807.0 m²`, `1.8 cm` dock) | [`docs/media/`](docs/media/) · `git checkout v1` |

> [!IMPORTANT]
> **Ownership, Licensing & Zero-Hardware Security Policy:**
> - **Software, Autonomy, Navigation & Simulation Developer:** **Naman Harshwal** (`namanharshwal@gmail.com`) — *Sole software developer of every ROS 2 node, Gazebo world/elevator/food model, multi-map manager, navigation stack, AR vision/sonar simulator, RViz2 C++ UI panel, tooling script, and documentation in this repository.*
> - **Hardware, Mechanical Design Engineer & Owner of Roboroid Company & Robot Platform:** **Rajkumar Rao**
> - Distributed strictly under a **Proprietary Software License — All Rights Reserved** ([`LICENSE`](LICENSE), [`NOTICE`](NOTICE)). Strictly **simulation-only**: zero physical hardware configurations, microcontroller firmware, wiring pinouts, motor driver configs, or secret credentials exist anywhere in this repository ([`SECURITY.md`](SECURITY.md)).

---

## Live v2 Autonomous 5-Floor SLAM Mapping Demonstration

> **Zero-Prior-Map Autonomous Mapping Run:** Blank SLAM on Floor 2 (`474.6 m²`) → Panoramic Elevator (`F2 → F4`) → Fresh Floor 4 Suites SLAM (`250.0 m²`) → Floor 3 Atrium SLAM (`246.7 m²`) → Floor 5 Penthouse & Spa SLAM (`317.7 m²`) → Floor 1 Lobby & Bistro SLAM (`224.7 m²`) → Elevator Return (`F1 → F2`) → **Floor 2 Home Charging Dock (`(-0.001, 7.870)`, `0.0°` yaw error)**. Total: **`1,513.8 m²` · `40` Frontier Goals · `15/15` Elevator Ops · `0` Stalls**.

<div align="center">
  <img src="docs/media/v2_mapping/mapping_v2_preview.webp" alt="Commercial Hotel Serving Robot v2 — 5-Floor Autonomous SLAM Mapping Demo" width="100%" />
</div>

- **Full 720p Narrated 5-Floor SLAM Mapping Video (`02:44`, H.264 + AAC, Ad-Free / No Hardware Specs):**
  - Repository Copy: [`docs/media/v2_mapping/nammy_v2_multifloor_mapping_demo.mp4`](docs/media/v2_mapping/nammy_v2_multifloor_mapping_demo.mp4)
  - Direct Raw Stream / Download: [`nammy_v2_multifloor_mapping_demo.mp4` (GitHub Raw)](https://github.com/namanharshwal/Commercial-Hotel-Serving-Robot-v1-Simulation/raw/main/docs/media/v2_mapping/nammy_v2_multifloor_mapping_demo.mp4)

| Mapping Stage | Real Live `slam_toolbox` Output & Verified Telemetry | Capture |
| :--- | :--- | :---: |
| **1. Five Saved SLAM Grids** | `F1: 224.7 m²` · `F2: 474.6 m²` · `F3: 246.7 m²` · `F4: 250.0 m²` · `F5: 317.7 m²` (**`1,513.8 m²`** saved under [`maps/v2_slam/`](maps/v2_slam/)) | ![All 5 SLAM Maps](docs/media/v2_mapping/map_01_all_5_slam_maps.png) |
| **2. Floor 2 Dining SLAM** | Started from blank `8.7 m²` → **`474.6 m²`** (`10/10` Yamauchi frontiers: tables, bar, kitchen & walls) | ![Floor 2 SLAM](docs/media/v2_mapping/map_02_f2_dining_slam.png) |
| **3. Panoramic Lift Transit** | Stepped-hop approach → ground-truth portal guard → `F2 → F4` ride (**`15/15`** ops, `0` stalls) | ![Elevator Ride](docs/media/v2_mapping/map_03_elev_ride.png) |
| **4. Floor 4 Suites SLAM** | Fresh blank map after exit → crimson suites corridor & pantry (**`250.0 m²`**, `9/9` goals) | ![Floor 4 SLAM](docs/media/v2_mapping/map_04_f4_suites_slam.png) |
| **5. F5 Penthouse & F1 Lobby** | Sky Bar, VIP Lounge & Spa (**`317.7 m²`**) + Grand Lobby, Bistro & Concierge (**`224.7 m²`**) | ![Floor 5 SLAM](docs/media/v2_mapping/map_05_f5_penthouse_slam.png) |
| **6. Return to Floor 2 Dock** | Four uninterrupted stepped hops (`19.2 m`) back onto Home Charging Pad at **`(-0.001, 7.870)` · `0.0°` yaw** | ![Final Dock](docs/media/v2_mapping/map_06_final_dock.png) |

```bash
# Run the complete autonomous 5-floor SLAM mapping & return-to-dock mission
ros2 launch nammy_navigation hotel_multifloor_mapping_v2.launch.py auto_start:=true
```

---

## Live v2 Multi-Floor Simulation Demonstration

> **Full 5-Floor Autonomous Shift Highlight Reel:** Floor 2 Dining & Kitchen Load → Panoramic Glass Elevator (`F2 → F4`) & Live Map Swap → Floor 4 Suites Room Service & Pantry → `F4 → F3` Atrium Conference → `F3 → F5` Penthouse Sky Bar, VIP Lounge & Spa → `F5 → F1` Grand Bistro, Suite 101 & Concierge → Return & Floor 2 Home Charging Dock.

<div align="center">
  <img src="docs/media/v2/simulation_v2_preview.webp" alt="Commercial Hotel Serving Robot v2 — 5-Floor Autonomous Multi-Map Simulation Demo" width="100%" />
</div>

- **Full 720p Narrated v2 Simulation Demonstration (`02:51`, `30.8 MB`, H.264 + AAC, Ad-Free / No Hardware Specs):**
  - Repository Copy: [`docs/media/v2/nammy_v2_simulation_demo.mp4`](docs/media/v2/nammy_v2_simulation_demo.mp4)
  - Direct Raw Stream / Download: [`nammy_v2_simulation_demo.mp4` (GitHub Raw)](https://github.com/namanharshwal/Commercial-Hotel-Serving-Robot-v1-Simulation/raw/main/docs/media/v2/nammy_v2_simulation_demo.mp4)

### v2 Stage-by-Stage Visual Walkthrough

| Stage | Autonomous Multi-Floor Operation | Capture |
| :--- | :--- | :---: |
| **1. Unified 5-Floor Multi-Map** | Synchronized `720 × 560` occupancy grids (`F1`–`F5`) sharing `mx = 8.0 - wy, my = wx` with **25 BFS-verified stations** | ![5-Floor Multi-Map](docs/media/v2/v2_sim_01_multimap.png) |
| **2. Floor 2 Kitchen & Dining** | Undocks from Home Pad, aligns at Executive Kitchen Pass, loads dual gourmet trays, serves Table 1 & VIP Table 4 | ![Floor 2 Dining](docs/media/v2/v2_sim_02_f2_dining.png) |
| **3. Panoramic Elevator Ride** | Boards glass elevator with Z-aware trays, locks doors via ground-truth portal guard, levels within **±2.5 mm** (`0.0 mm` sill step) | ![Elevator Ride](docs/media/v2/v2_sim_03_elevator_ride.png) |
| **4. Floor 3 Atrium Conference** | Hot-swaps map to `floor_3_conference.yaml`, re-seeds AMCL inside cab, navigates around central atrium to Conference Hall A | ![Floor 3 Conference](docs/media/v2/v2_sim_04_f3_conference.png) |
| **5. Floor 5 Penthouse & Spa** | Ascends to `+14.125 m`, executes Sky Bar pickup, Skyline VIP Lounge delivery, and Wellness Spa Reception check-in | ![Floor 5 Penthouse](docs/media/v2/v2_sim_05_f5_penthouse.png) |
| **6. End-of-Shift Dock Capture** | Completes `F5 → F1 → F2` loop (**20/20** elevator ops, **7** deliveries, **0** stalls); clean Floor 2 Home Pad capture\* | ![Floor 2 Dock](docs/media/v2/v2_sim_06_dock.png) |

*\*Note: The 2-hour raw screen capture ended right before the final `F1 → F2 → Dock` return leg; the live v2 simulation run itself completed and docked on Floor 2 at Gazebo `(0.048, 7.729, 3.645)`.*

<details>
<summary><strong>View Preserved v1 Single-Floor Simulation Demo (git tag <code>v1</code>)</strong></summary>

- v1 single-floor video: [`docs/media/nammy_simulation_demo.mp4`](docs/media/nammy_simulation_demo.mp4) (`02:21`, `16.6 MB`, `44/44` frontiers, `807.0 m²`, dynamic cart detour, dish bussing, `1.8 cm` dock lock).
- v1 animated preview: [`docs/media/simulation_demo_preview.webp`](docs/media/simulation_demo_preview.webp) and captures `docs/media/sim_01_slam.png`–`sim_06_dock_charging.png`.

</details>

---

## What's New in v2 (vs. v1 Tag `v1`)

| Capability | v1 Baseline (Tag `v1`) | v2 Multi-Floor Upgrade (`main`) |
| :--- | :--- | :--- |
| **Hotel Environment** | Floor-2 Dining Suite (`grand_luxury_hotel.sdf`) | **5 unique floors** (`grand_luxury_hotel_v2.sdf`): Lobby, Dining, Atrium Conference, Guest Suites & Penthouse Spa |
| **Registered Destinations** | 8 Floor-2 waypoints (`dock`, `kitchen`, `table_1`–`6`) | **25 mapped stations** across F1–F5 (`maps/v2/multifloor_destinations_v2.json`) |
| **Vertical Transport** | Single level only | **Panoramic Glass Elevator** (`hotel_panoramic_elevator`) with **0.0 mm** flush sills, PID `(200k, 150k, 7k)`, **±2.5 mm** settle & doorway clearance guard |
| **Localization & Maps** | Single static map (`grand_celeste_hotel_f2`) | **Runtime multi-map hot-swap** (`v2_multimap_manager.py` via `/map_server/load_map`, costmap reset & AMCL re-seed) |
| **Payload Tracking** | 2D XY + fixed Floor-2 tray heights (`50 Hz`) | **Z-aware 3D tray pose tracking** (`50 Hz`) lifting dual trays smoothly inside the moving elevator cab |
| **Vision Perception** | 2D RViz2 `CameraPanel` HUD | **+ Live 3D AR Frustum & PointClouds** in RViz2 (`/vision/projected_markers`, `/vision/projected_points`, `/vision/projected_image_cloud`) |
| **World & Map Generation** | Hand-authored SDF + SLAM | Reproducible Python generators: [`tools/build_hotel_v2_world.py`](tools/build_hotel_v2_world.py) & [`tools/generate_v2_floor_maps.py`](tools/generate_v2_floor_maps.py) |
| **Dedicated v2 Launches** | `hotel_food_service_showcase.launch.py` | **+ `hotel_multifloor_service_v2.launch.py`**, `hotel_world_v2.launch.py`, `hotel_nav_v2.launch.py` (all v1 launches remain functional) |

---

## System Architecture & Multi-Floor Flow

```mermaid
flowchart LR
    subgraph GZ["Gazebo Harmonic v2 (200 Hz Physics)"]
        WORLD["5-Floor Grand Celeste v2 SDF"]
        ELEV["Panoramic Glass Elevator (PID + Flush Sills)"]
        ROBOT["Nammy DiffDrive + LiDAR + IMU + RGB Camera"]
    end

    BRIDGE["ros_gz_bridge_v2.yaml + /clock"]
    EKF["30 Hz EKF Sensor Fusion"]
    AMCL["AMCL + /map_server/load_map"]
    MAPMGR["v2_multimap_manager (Atomic Swap + Reset)"]
    ECTRL["v2_elevator_controller (Interlocks + ±2.5mm)"]
    VISION["sim_hotel_vision_node (HUD + 3D AR Frustum)"]
    NAV2["Nav2 A* + 15 Hz DWB (nav2_sim_v2_params)"]
    DIR["v2_multifloor_service_director (50 Hz Z-Aware Trays)"]

    ROBOT --> BRIDGE
    ELEV <--> BRIDGE
    BRIDGE -->|"/odom, /imu/data"| EKF
    EKF -->|"/odometry/filtered + TF"| AMCL
    BRIDGE -->|"/scan"| AMCL
    BRIDGE -->|"/camera/image_raw, /camera_info"| VISION
    VISION -->|"/vision/projected_* + HUD"| RVIZ["RViz2 navigation_v2.rviz"]
    DIR <-->|"/v2/elevator/command & state"| ECTRL
    ECTRL -->|"20 Hz Joint Targets"| BRIDGE
    DIR <-->|"/v2/multimap/switch & status"| MAPMGR
    MAPMGR -->|"/map_server/load_map + /initialpose"| AMCL
    MAPMGR -->|"Clear Global/Local Costmaps"| NAV2
    DIR -->|"NavigateToPose + Portal Guards"| NAV2
    NAV2 -->|"/cmd_vel"| BRIDGE
    DIR -->|"50 Hz set_pose_vector"| WORLD
```

### Verified Full 5-Floor Autonomous Shift Sequence

```mermaid
flowchart LR
    F2A["F2 Dock -> Kitchen -> T1 & VIP T4"] --> E1["Elev F2 → F4 + Map Swap"]
    E1 --> F4["F4 Suite 402 Serve, 401 Bussing & Pantry"]
    F4 --> E2["Elev F4 → F3 + Map Swap"]
    E2 --> F3["F3 Atrium Loop -> Conference Hall A"]
    F3 --> E3["Elev F3 → F5 + Map Swap"]
    E3 --> F5["F5 Sky Bar -> VIP Lounge -> Spa Desk"]
    F5 --> E4["Elev F5 → F1 + Map Swap"]
    E4 --> F1["F1 Bistro -> Suite 101 -> Concierge"]
    F1 --> E5["Elev F1 → F2 + Dock"]
```

---

## Five-Floor Hotel World & 25 Mapped Stations

All five floors share an identical **`720 × 560 px` (`0.050 m/px`, `origin [-10.0, -11.0, 0.0]`)** grid coordinate frame:

$$m_x = 8.0 - w_y, \qquad m_y = w_x$$

| Floor | Elevation (`Z`) | Cabin Joint (`m`) | Environment Theme | Registered Stations (`25` total) |
| :---: | :---: | :---: | :--- | :--- |
| **F1** | `+0.120 m` | `-3.525 m` | Grand Lobby, Bistro & Suite 101 | `f1_reception`, `f1_lounge`, `f1_suite_101`, `f1_bistro` *(4)* |
| **F2** | `+3.645 m` | `0.000 m` | Executive Dining, Kitchen & Home Dock | `dock`, `f2_kitchen`, `f2_table_1`..`f2_table_6`, `f2_bar` *(9)* |
| **F3** | `+7.125 m` | `+3.480 m` | Open Atrium & Conference Wing | `f3_conference_a`, `f3_podium_coffee`, `f3_study_west`, `f3_banquet_east` *(4)* |
| **F4** | `+10.625 m` | `+6.980 m` | Guest Suites 401–404 & Pantry | `f4_pantry`, `f4_suite_401`, `f4_suite_402`, `f4_suite_403`, `f4_suite_404` *(5)* |
| **F5** | `+14.125 m` | `+10.480 m` | Penthouse Sky Bar, Lounge & Spa | `f5_sky_bar`, `f5_lounge_nw`, `f5_spa_reception` *(3)* |

Full portal coordinates, floor maps, and safety clearance rules are documented in [**`docs/MULTIFLOOR_AND_ELEVATOR_V2.md`**](docs/MULTIFLOOR_AND_ELEVATOR_V2.md) and [**`maps/README.md`**](maps/README.md).

---

## Track A — Beginner's Guide (Zero Robotics Background)

New to ROS 2, Gazebo, or multi-floor robotics? Read [**`docs/REAL_VS_SIMULATION.md`**](docs/REAL_VS_SIMULATION.md) and [**`docs/HOTEL_SERVICE_WORKFLOWS.md`**](docs/HOTEL_SERVICE_WORKFLOWS.md). In plain English:

1. **Building Blueprint (`URDF`)**: Defines Nammy's exact dimensions, wheel spacing, sensors, and tray heights.
2. **Gazebo Harmonic (`3D World`)**: Simulates gravity, marble floors, 5 hotel stories, diners, food trays, and the moving glass elevator at `200 Hz`.
3. **ROS 2 Jazzy (`Intercom`)**: Connects independent programs (**Nodes**) over named streams (**Topics**), tasks (**Actions**), and spatial rulers (**TF**).
4. **Multi-Map Brain + Elevator Interlock**: When Nammy rides the lift from Floor 2 to Floor 4, it locks all doors, verifies the floor is flush within **`±2.5 mm`**, swaps the active blueprint map inside RViz2, resets its obstacle memory, and rolls straight out into the Suites hallway!
5. **RViz2 AR Vision (`navigation_v2.rviz`)**: Projects the robot's live camera view and bounding boxes directly in 3D space floating ahead of the robot on the floor map.

---

## Track B — Physical Robot vs. Simulation Digital Twin

The simulation runs the **exact same high-level autonomy algorithms** (`EKF`, `SLAM`, `AMCL`, `Nav2`, `Docking`, `Multi-Map Switching`, `Elevator Interlocks`, `Vision`) used on physical hospitality robots—only the bottom hardware I/O layer is replaced cleanly by Gazebo physics and virtual sensor bridges ([**`docs/REAL_VS_SIMULATION.md`**](docs/REAL_VS_SIMULATION.md)). No physical hardware configurations, wiring diagrams, or microcontroller firmware exist in this repository.

| Subsystem | Conceptual Physical Hotel Robot | Simulation Digital Twin (Ubuntu 24.04) |
| :--- | :--- | :--- |
| **Chassis & Drivetrain** | Differential drive + 4 casters (`57.93 kg`) | Gazebo `DiffDrive` plugin (`R=0.050 m`, `L=0.380 m`) |
| **360° LiDAR, IMU & Sonar** | Optical laser, MEMS gyro, bumper acoustics | GPU raycast `/scan`, `Imu` `/imu/data`, 4× `15°` sonar cones |
| **Lift Communication** | Building elevator API / PLC dry contacts | `v2_elevator_controller.py` + `hotel_panoramic_elevator` PID joints |
| **Floor Map Switching** | Stored building map bank per floor | `v2_multimap_manager.py` calling `/map_server/load_map` |
| **AR Camera Vision** | Forward torso color camera | OGRE2 RGB camera + `sim_hotel_vision_node` 3D frustum & PointClouds |
| **Dual Trays & Power BMS** | Dual shelves + smart dock charger | `50 Hz` Z-aware tray lock + virtual `24V 30Ah` LiFePO₄ BMS |

---

## Track C — Physics, Kinematics & Mathematical Foundations

Full derivations live in [**`docs/MATHEMATICS_AND_PHYSICS.md`**](docs/MATHEMATICS_AND_PHYSICS.md) (Sections 1–9 cover v1 core kinematics, dynamics, EKF, SLAM, Frontiers, AMCL, DWB, docking, sonar, vision & battery; **Section 10** covers all v2 multi-floor elevator, coordinate transform, and 3D AR projection math):

| Layer | Governing Equation | Key Tuned Parameters |
| :--- | :--- | :--- |
| **Liquid Slosh Margin** | $\theta_{\text{slosh}} = \arctan(\|a_{\text{horiz}}\|/g)$ | $a_x = 0.40$, $d_x = -0.45\ \text{m/s}^2 \Rightarrow \theta_{\text{slosh}} \le 2.63^\circ$ |
| **Diff-Drive Kinematics** | $v_x = \frac{R}{2}(\dot{\phi}_R+\dot{\phi}_L),\ \omega_z = \frac{R}{L}(\dot{\phi}_R-\dot{\phi}_L)$ | $R = 0.050\ \text{m}$, $L = 0.380\ \text{m}$, $b = 0.190\ \text{m}$ |
| **Unified Multi-Map Transform** | $m_x = 8.0 - w_y,\quad m_y = w_x,\quad \psi_m = \psi_w - \pi/2$ | `720×560 px`, `0.050 m/px`, `origin [-10, -11, 0]` |
| **Elevator PID Leveling** | $u(t) = K_p e + K_i \int e\,dt + K_d \dot{e}$ | `Kp=200k`, `Ki=150k`, `Kd=7k`, `imax=10k`, settle `±2.5 mm` |
| **Z-Aware Tray SE(3) Lock** | $\mathbf{p}_{\text{dish}}(t) = \mathbf{p}_r(t) + R(\mathbf{q}_r)\mathbf{p}_{\text{off}}$ | `50 Hz`, `x=+0.3215 m`, `z_low=0.7812`, `z_up=1.0620 m` |
| **3D AR Pinhole Back-Projection** | $X = \frac{(u-c_x)Z}{f_x},\ Y = \frac{(v-c_y)Z}{f_y}$ | `640×480` intrinsics from `/camera/camera_info` |

---

## Modular Workspace & Documentation Matrix

| Manual / Directory | Guide | Scope |
| :--- | :--- | :--- |
| **v2 Multi-Floor & Elevator Manual** | [`docs/MULTIFLOOR_AND_ELEVATOR_V2.md`](docs/MULTIFLOOR_AND_ELEVATOR_V2.md) | 5 floors, 25 stations, elevator PID & sill geometry, doorway guard, multi-map swap & AR projection |
| **Mathematics & Physics** | [`docs/MATHEMATICS_AND_PHYSICS.md`](docs/MATHEMATICS_AND_PHYSICS.md) | Complete derivations (v1 core + v2 Section 10 elevator, multi-map & AR math) |
| **Real vs. Simulation Twin** | [`docs/REAL_VS_SIMULATION.md`](docs/REAL_VS_SIMULATION.md) | Beginner robotics primer & 15-subsystem digital twin parity |
| **Hotel Service Workflows** | [`docs/HOTEL_SERVICE_WORKFLOWS.md`](docs/HOTEL_SERVICE_WORKFLOWS.md) | v1 Floor-2 dining shift + v2 full 5-floor autonomous service route |
| **System Architecture** | [`docs/ARCHITECTURE.md`](docs/ARCHITECTURE.md) | 12 ROS 2 packages, Gazebo plugins, bridges, topics & services |
| **Installation Guide** | [`docs/INSTALLATION.md`](docs/INSTALLATION.md) | Fresh Ubuntu 24.04 LTS → Intel Core i5 tuned ROS 2 Jazzy + Gazebo Harmonic setup |
| **Folder Guides** | [`docs/`](docs/README.md) · [`maps/`](maps/README.md) · [`tools/`](tools/README.md) · [`scripts/`](scripts/README.md) | Media index, v1+v2 maps, SDF/PGM generators, installer, verifier & security auditor |
| **All 12 ROS 2 Packages (`src/*`)** | `nammy_{audio,bringup,camera,description,exploration,gazebo,led,mapping,navigation,sonar,teleop,touch_button}` | Every package includes its own structured `README.md` |

---

## Ubuntu 24.04 Deployment & Launch Modes

### 1. One-Command Automated Setup & Verification

```bash
sudo apt update && sudo apt install -y git curl
git clone https://github.com/namanharshwal/Commercial-Hotel-Serving-Robot-v1-Simulation.git
cd Commercial-Hotel-Serving-Robot-v1-Simulation
bash scripts/install_ubuntu24_sim.sh
source ~/.bashrc
bash scripts/verify_simulation.sh
```

### 2. v2 Multi-Floor & v1 Single-Floor Launch Modes

| Mode | Command | Intended Outcome |
| :--- | :--- | :--- |
| **v2 Autonomous 5-Floor Mapping** | `ros2 launch nammy_navigation hotel_multifloor_mapping_v2.launch.py auto_start:=true` | Blank SLAM across F2→F4→F3→F5→F1, saves 5 `.pgm/.yaml` maps & docks at F2 |
| **v2 Full 5-Floor Autonomous Shift** | `ros2 launch nammy_navigation hotel_multifloor_service_v2.launch.py` | Complete shift: `F2 → F4 → F3 → F5 → F1 → F2 DOCK` + elevator + live AR |
| **v2 Multi-Map Interactive Nav2** | `ros2 launch nammy_gazebo hotel_nav_v2.launch.py` | 5-floor world + `v2_multimap_manager` + RViz2 AR HUD (`navigation_v2.rviz`) |
| **v2 5-Floor World + Bridge Only** | `ros2 launch nammy_gazebo hotel_world_v2.launch.py` | Gazebo Harmonic 5-floor hotel + panoramic elevator + EKF + manual control |
| **v1 Full Floor-2 Food Service** | `ros2 launch nammy_navigation hotel_food_service_showcase.launch.py` | Preserved v1 dining showcase, dynamic luggage cart detour & bussing |
| **v1 Autonomous Frontier SLAM** | `ros2 launch nammy_gazebo hotel_explore.launch.py` | Autonomous `44/44` frontier mapping across Floor 2 (`807.0 m²`) |
| **1:1 URDF Inspection** | `ros2 launch nammy_description view_robot.launch.py` | Standalone CAD envelope & frame tree inspection in RViz2 |

---

## Repository Layout

```text
Commercial-Hotel-Serving-Robot-v1-Simulation/
├── README.md                              # Master v2 engineering reference & showcase hub (v1 tagged)
├── LICENSE / NOTICE / SECURITY.md         # Proprietary license, authorship & zero-hardware policy
├── requirements.txt                       # Ubuntu 24.04 Python simulation dependencies
├── docs/
│   ├── MULTIFLOOR_AND_ELEVATOR_V2.md      # Dedicated v2 5-floor, elevator, multi-map & AR manual
│   ├── INSTALLATION.md / ARCHITECTURE.md  # Ubuntu 24.04 setup & full 12-package architecture
│   ├── MATHEMATICS_AND_PHYSICS.md         # Complete derivations (Sections 1–10)
│   ├── REAL_VS_SIMULATION.md              # Beginner guide & digital twin parity
│   ├── HOTEL_SERVICE_WORKFLOWS.md         # v1 Floor-2 & v2 5-floor service shifts
│   └── media/
│       ├── v2_mapping/                    # Clean v2.1 5-floor SLAM MP4, WebP hero & 6 PNGs
│       ├── v2/                            # Clean v2 720p MP4, WebP hero & 6 README PNGs
│       └── *.{mp4,webp,png}               # Preserved v1 single-floor showcase media
├── maps/
│   ├── v2_slam/                           # Live-generated F1–F5 SLAM grids & JSON report
│   ├── v2/                                # Synchronized F1–F5 PGM/YAML + 25-station JSON
│   └── grand_celeste_hotel_f2.*           # Preserved v1 Floor-2 SLAM map & JSON
├── tools/
│   ├── README.md                          # Generator & BFS verification documentation
│   ├── build_hotel_v2_world.py            # Generates 5-floor grand_luxury_hotel_v2.sdf
│   └── generate_v2_floor_maps.py          # Slices 3D SDF into F1–F5 PGMs & checks reachability
├── scripts/
│   ├── install_ubuntu24_sim.sh            # Automated Ubuntu 24.04 installer & colcon builder
│   ├── download_gazebo_assets.sh          # Official Gazebo Fuel 3D model pre-cacher (25 models)
│   ├── verify_simulation.sh               # Checks all 12 pkgs, URDF, v1+v2 launches & security
│   ├── security_check.py                  # Static secret/path/hardware-exclusion/copyright audit
│   └── manual_teleop.sh                   # Dead-man-protected manual teleoperation launcher
└── src/
    ├── nammy_gazebo/                      # v1+v2 SDF worlds, panoramic elevator, bridges & models
    ├── nammy_navigation/                  # v1+v2 Nav2, multi-map, elevator, SLAM mapper & C++ UI
    ├── nammy_camera/                      # HOG/HSV vision + 3D RViz2 AR frustum & pointclouds
    └── nammy_{audio,bringup,description,exploration,led,mapping,sonar,teleop,touch_button}/
```

---

<div align="center">

**Commercial Hotel Serving Robot v2 — 5-Floor Autonomous Simulation Platform**  
Copyright © 2026 **Naman Harshwal**. All Rights Reserved.  
*Software, Autonomy & Simulation Developer: **Naman Harshwal*** · *Hardware, Design Engineer & Owner of Roboroid: **Rajkumar Rao***

</div>

<!--
  Commercial Hotel Serving Robot v1 — Autonomous Gazebo & ROS 2 Simulation
  Copyright (c) 2026 Naman Harshwal. All Rights Reserved.
  Lead Robotics, Software & Simulation Developer : Naman Harshwal <namanharshwal@gmail.com>
  Hardware, Mechanical Design & Roboroid Owner   : Rajkumar Rao
  License: Proprietary — All Rights Reserved (see LICENSE)
-->

<div align="center">

[← Root README](../../README.md) · [Math & Physics](../../docs/MATHEMATICS_AND_PHYSICS.md) · [Architecture](../../docs/ARCHITECTURE.md) · [Hotel Workflows](../../docs/HOTEL_SERVICE_WORKFLOWS.md)

</div>

---

# `nammy_gazebo` — The Grand Celeste 6-Floor Hotel World & Physics Engine

| Package Metadata | Specification |
| :--- | :--- |
| **ROS 2 Package** | `nammy_gazebo` |
| **Build Type** | `ament_cmake` |
| **Subsystem Layer** | Core Simulation — 3D World Physics, Sensor Bridge & Gourmet Models |
| **World Asset** | `worlds/grand_luxury_hotel.sdf` (`200 Hz` physics step, `807.0 m²` Floor-2 suite) |
| **Primary Launches** | `hotel_world.launch.py` · `hotel_explore.launch.py` · `hotel_nav.launch.py` |

---

## 1. Plain-English Overview & Hospitality Role

**`nammy_gazebo`** builds the virtual luxury hotel inside **Gazebo Harmonic**—replacing physical concrete, porcelain plates, guests, and glass facades with physically simulated rigid bodies, friction surfaces, optical lighting, and virtual sensors:
- **Enclosed Perimeter Glass Cover:** Properly seals exterior Floor-2 glazing so laser rays register crisp architectural walls cleanly.
- **Inward-Oriented Guest Seating:** Sofas and dining chairs face seated guest actors across Tables 1–6.
- **Gourmet Orders & Corridor Obstacles:** Houses all photorealistic plated meals (`order_t1`–`order_t6`), cleared dish bussing stacks (`bussing_cleared_stack`), Chef Kitchen Prep Counter, and dynamic bellhop luggage cart (`hotel_luggage_cart`).

---

## 2. Bridge & Physics Dataflow

```mermaid
flowchart LR
    ROS_OUT["Nav2 / Teleop (/cmd_vel)"] -->|"ROS_TO_GZ"| BR["ros_gz_bridge (ros_gz_bridge.yaml)"]
    BR -->|"gz.msgs.Twist"| DIFF["Gazebo DiffDrive + 200 Hz Physics Solver"]
    DIFF -->|"World Motion"| SENS["OGRE2 Ray-Trace LiDAR + RGB Camera + IMU"]
    SENS -->|"GZ_TO_ROS"| BR
    BR -->|"/scan, /odom, /imu/data, /camera/image_raw, /joint_states, /clock"| STACK["ROS 2 Autonomy Stack"]
```

> [!NOTE]
> Raw `/odom` from Gazebo intentionally omits broadcasting `odom → base_footprint` TF so `robot_localization` (`ekf.yaml`) owns a single conflict-free `odom → base_footprint` transform.

---

## 3. Real Physical Robot vs. Simulation Equivalence

| Aspect | Real Hotel Floor Environment | Simulation (`nammy_gazebo`) |
| :--- | :--- | :--- |
| **Physical Venue** | Multi-floor boutique restaurant, kitchen pass & marble corridors | `grand_luxury_hotel.sdf` (`807.0 m²` enclosed Floor-2 suite at `z = 3.625 m`) |
| **Sensor Signals** | Rotating optical laser, chest webcam & solid-state gyro wires | Bridged `LaserScan` (`/scan`), `Imu` (`/imu/data`), `Image` (`/camera/image_raw`) & `/clock` |
| **Plated Payloads** | Physical kitchen bowls, steak plates, coffee cups & luggage trolleys | Self-contained 3D `.SDF` models + bundled `fuel_props` without external lookup failures |

---

## 4. Physics Solver Constants (`grand_luxury_hotel.sdf`)

| Parameter | Calibrated Value | Physical Role |
| :--- | :---: | :--- |
| **Max Physics Step (`Δt`)** | `0.005 s` (`200 Hz`) | Guarantees crisp caster/floor contact stability for `57.93 kg` robot hull |
| **Real-Time Factor (`RTF`)** | `1.0` (`200` updates/s) | Keeps simulated timing synchronized 1:1 with real wall-clock pacing |
| **Gravitational Field (`g`)** | `(0,\ 0,\ -9.80)\ \text{m/s}^2$ | Produces accurate wheel normal force $N = m g \approx 567.7\ \text{N}$ |
| **Active GZ Systems** | `Physics`, `UserCommands`, `SceneBroadcaster`, `Sensors` (`ogre2`), `Imu` | Computes dynamics, OGRE2 camera/laser rays, and `/world/.../set_pose_vector` |

---

## 5. Package Inventory & Bridged ROS 2 Contracts

| Directory / Asset | Role |
| :--- | :--- |
| `worlds/grand_luxury_hotel.sdf` | Complete 6-floor hotel architectural environment & OGRE2 scene configuration |
| `config/ros_gz_bridge.yaml` | Bidirectional bridge for `/cmd_vel`, `/odom`, `/scan`, `/imu/data`, `/camera/*`, `/joint_states`, `/clock` |
| `models/` (`11` directories) | `nammy_robot`, `kitchen_prep_counter`, `order_t1_steak_feast`..`order_t6_cake_refreshment`, `bussing_cleared_stack`, `hotel_luggage_cart`, `fuel_props` |
| `maps/` | Runtime copy of `grand_celeste_hotel_f2.{pgm,yaml}` & `hotel_destinations_gazebo.json` |
| `launch/hotel_world.launch.py` | Starts Gazebo world + bridge + EKF (`rviz`, `teleop`, `gui`, `use_ekf`) |
| `launch/hotel_explore.launch.py` | Starts Phase A Yamauchi frontier SLAM mapping + map saver (`map_name`, `rviz`, `return_home`) |
| `launch/hotel_nav.launch.py` | Starts AMCL/SLAM Nav2 navigation + docking server + RViz2 (`localization:=slam\|amcl`, `map`, `rviz`) |
| `worlds/grand_luxury_hotel_v2.sdf` *(v2)* | 5-floor Grand Celeste v2 SDF world (`F1`–`F5`) with portable `model://nammy_robot` & panoramic elevator |
| `config/ros_gz_bridge_v2.yaml` *(v2)* | Bridges robot sensors/actuators plus elevator cabin lift & all 12 floor/cab door joint controllers |
| `models/hotel_panoramic_elevator/` *(v2)* | Flush `0.0 mm` landing sills, `2 mm` cab seam, `40000 N` lift PID `(200k, 150k, 7k)` & glass cab doors |
| `maps/v2/` *(v2)* | Runtime copy of synchronized F1–F5 PGMs/YAMLs & `multifloor_destinations_v2.json` |
| `launch/hotel_world_v2.launch.py` *(v2)* | Starts v2 5-floor Gazebo world + elevator bridge + EKF (`rviz`, `gui`, `teleop`, `use_ekf`) |
| `launch/hotel_nav_v2.launch.py` *(v2)* | Starts v2 world + `map_server` + AMCL + Nav2 + `v2_multimap_manager` + `navigation_v2.rviz` |

---

## 6. Build, Launch & Verification Commands

```bash
# v2: Launch 5-Floor World + Panoramic Elevator + Multi-Map Nav2
ros2 launch nammy_gazebo hotel_nav_v2.launch.py

# 1. Open v1 Hotel World + Manual Driving Terminal
ros2 launch nammy_gazebo hotel_world.launch.py teleop:=true

# 2. Launch Phase A Autonomous Frontier SLAM Exploration
ros2 launch nammy_gazebo hotel_explore.launch.py

# 3. Launch Pre-Mapped AMCL Navigation & Custom RViz UI
ros2 launch nammy_gazebo hotel_nav.launch.py localization:=amcl
```

---

<div align="center">

**Copyright © 2026 Naman Harshwal. All Rights Reserved.**  
*Software, Autonomy & Simulation Developer: **Naman Harshwal*** · *Hardware, Design Engineer & Owner of Roboroid: **Rajkumar Rao***

</div>

<!--
  Commercial Hotel Serving Robot v1 — Autonomous Gazebo & ROS 2 Simulation
  Copyright (c) 2026 Naman Harshwal. All Rights Reserved.
  Lead Robotics, Software & Simulation Developer : Naman Harshwal <namanharshwal@gmail.com>
  Hardware, Mechanical Design & Roboroid Owner   : Rajkumar Rao
  License: Proprietary — All Rights Reserved (see LICENSE)
-->

# `nammy_gazebo` — The Grand Celeste 6-Floor Hotel World & Physics Engine

> **Plain-English Summary (For Zero Robotics Background):**  
> `nammy_gazebo` builds the entire virtual luxury hotel—walls, floors, glass storefronts, dining tables, seating sofas, seated hotel guests, the chef's kitchen counter, the wireless charging dock, plated gourmet dishes, and a mobile luggage cart—inside **Gazebo Harmonic**, a real-time 3D physics engine. Every wheel spin, collision surface, light shadow, camera pixel, and laser reflection is calculated at `200 Hz` physics ticks so the navigation software reacts identically to how it behaves on a real hotel floor.

---

## 1. Hotel Service Role & Environment Design

Instead of testing a heavy dining robot around fragile porcelain dishes and real guests during early tuning, `nammy_gazebo` recreates **Floor 2 Restaurant & Lounge of "The Grand Celeste" (`675 × 517` mapped cells ≈ `807.0 m²` explored)** with:
1. **Six Distinct Service Stations + Kitchen Pass + Home Charging Dock** (`maps/hotel_destinations_gazebo.json`).
2. **Perimeter Glass Cover & Enclosures:** Properly sealed exterior glass storefronts so simulated laser scans register room boundaries cleanly rather than leaking rays infinitely outdoors.
3. **Ergonomic Dining Seating:** Sofas and dining chairs oriented directly facing each dining table, inhabited by static seated/standing guest models wearing realistic attire recognized by Nammy's vision pipeline.
4. **Realistic Dishware Props & Dynamic Luggage Cart:** `hotel_luggage_cart` can be spawned along corridor lanes (`T1 -> T2`) to force live costmap rerouting and sonar safety responses.

---

## 2. Physics Engine, Solver Tuning & Bridge Architecture

### 2.1 Simulation Time-Stepping (`worlds/grand_luxury_hotel.sdf`)
| Physics Parameter | Configured Value | Why It Matters for Hotel Food Delivery |
|---|---|---|
| **Max Step Size (`Δt_phys`)** | `0.005 s` (`200 Hz`) | Prevents wheel micro-chatter on hardwood/marble seams and keeps heavy rigid-body contacts (`57.93 kg`) numerically stable |
| **Real-Time Update Rate** | `200 Hz` (`RTF = 1.0`) | Keeps virtual time synchronized 1:1 with human perception and video demonstrations |
| **Gravity (`g`)** | `(0, 0, -9.80) m/s²` | Accurate normal force `N = m · g ≈ 567.7 N` for caster friction and tipping thresholds |
| **Active Gazebo Systems** | `Physics`, `UserCommands`, `SceneBroadcaster`, `Sensors` (`ogre2`), `Imu` | Renders real-time OGRE2 shaders, GPU ray-traced LiDAR/RGB camera sensors, IMU linear/angular acceleration, and pose commands |

### 2.2 Bidirectional ROS 2 ↔ Gazebo Bridge (`config/ros_gz_bridge.yaml`)
| Direction | ROS 2 Topic | Message Type | Purpose in Hotel Service |
|---|---|---|---|
| `ROS → GZ` | `/cmd_vel` | `geometry_msgs/Twist` | Sends linear `(m/s)` & angular `(rad/s)` velocity targets from Nav2/Teleop to wheel controllers |
| `GZ → ROS` | `/odom` | `nav_msgs/Odometry` | Raw differential-drive wheel encoder pose/twist feedback |
| `GZ → ROS` | `/scan` | `sensor_msgs/LaserScan` | Virtual 2D laser scan for mapping & AMCL/DWB obstacle clearing |
| `GZ → ROS` | `/imu/data` | `sensor_msgs/Imu` | Virtual MEMS gyro/accelerometer orientation and yaw rate |
| `GZ → ROS` | `/camera/image_raw` & `/camera/camera_info` | `sensor_msgs/Image`, `CameraInfo` | Chest camera RGB pixels and intrinsics (`Pinhole`) for hotel vision AI |
| `GZ → ROS` | `/joint_states` | `sensor_msgs/JointState` | Live left/right wheel rotation angles for RViz2 visualization |
| `GZ → ROS` | `/clock` | `rosgraph_msgs/Clock` | Global simulation time synchronization (`use_sim_time:=true`) |

> **TF Hygiene Design:** Raw `/odom` does **not** broadcast the `odom → base_footprint` TF directly from Gazebo; instead, `robot_localization` EKF fuses `/odom` + `/imu/data` and publishes a single conflict-free `odom → base_footprint` transform on `/tf`.

---

## 3. Gazebo Model & Prop Inventory (`models/`)

| Model Directory | Description in Hotel Floor 2 Scenario |
|---|---|
| `nammy_robot/` | Complete simulation SDF assembly (`57.93 kg`, CoM `(-0.0097, -0.000013, 0.7665) m`, `0.380 m` track) |
| `kitchen_prep_counter/` | Chef staging station pass (`[0.85, -1.32]` zone) where prepared dishes await pickup |
| `order_t1_steak_feast/` | Gourmet plated steak dinner order bound for Table 1 (North-East Banquet) |
| `order_t2_coffee_pastry/` | Morning coffee & pastry service tray bound for Table 2 (North-West Bistro) |
| `order_t3_bagel_brunch/` | Artisanal bagel brunch plate bound for Table 3 (Garden Alcove) |
| `order_t4_vip_cloche/` | Silver cloche covered VIP executive dish bound for Table 4 (VIP Marble Round) |
| `order_t5_salad_carafe/` | Fresh garden salad & beverage carafe bound for Table 5 (South Banquet Salon) |
| `order_t6_cake_refreshment/` | Dessert cake & refreshment order bound for Table 6 (South Bistro Window) |
| `bussing_cleared_stack/` | Stacked cleared plates collected from tables during end-of-shift dish bussing |
| `hotel_luggage_cart/` | Dynamic corridor obstacle spawned along aisles to test live DWB avoidance & rerouting |
| `fuel_props/` | Offline-bundled SDF props (`bagel_with_cheese`, `bowl`) so worlds load reliably without internet lookups |

---

## 4. Launch Workflows (`launch/`)

| Launch File | Key Arguments | What It Starts |
|---|---|---|
| `hotel_world.launch.py` | `rviz:=true\|false`, `teleop:=false\|true`, `gui:=true\|false`, `use_ekf:=true\|false` | Gazebo Harmonic + Grand Celeste Floor 2 SDF + `ros_gz_bridge` + EKF + `robot_state_publisher` + optional RViz2 & xterm keyboard teleop |
| `hotel_explore.launch.py` | `map_name:=grand_celeste_hotel_f2`, `rviz:=true\|false`, `return_home:=true\|false` | Phase A autonomous frontier SLAM mapping (`slam_toolbox` + Nav2 + `frontier_explorer.py` + auto return-to-dock + map saving) |
| `hotel_nav.launch.py` | `localization:=slam\|amcl`, `map:=<yaml>`, `rviz:=true\|false` | Complete Gazebo + Nav2 + AMCL/SLAM + `hotel_docking_server` + custom RViz2 panels (`Docking station` & `Camera`) |

```bash
# 1. Open Hotel World + Robot + Manual Driving Terminal
ros2 launch nammy_gazebo hotel_world.launch.py teleop:=true

# 2. Run Full Phase A Autonomous Room Exploration & SLAM Mapping
ros2 launch nammy_gazebo hotel_explore.launch.py

# 3. Launch Pre-Mapped AMCL Navigation Stack Ready for Service
ros2 launch nammy_gazebo hotel_nav.launch.py localization:=amcl
```

---

<div align="center">

**Copyright © 2026 Naman Harshwal. All Rights Reserved.**  
*Software, Autonomy & Simulation Developer: **Naman Harshwal*** · *Hardware, Design Engineer & Owner of Roboroid: **Rajkumar Rao***

</div>

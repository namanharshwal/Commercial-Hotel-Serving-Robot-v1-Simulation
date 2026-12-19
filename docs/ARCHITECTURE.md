<!--
  Commercial Hotel Serving Robot v1 — Autonomous Gazebo & ROS 2 Simulation
  Copyright (c) 2026 Naman Harshwal. All Rights Reserved.
  Lead Robotics, Software & Simulation Developer : Naman Harshwal <namanharshwal@gmail.com>
  Hardware, Mechanical Design & Roboroid Owner   : Rajkumar Rao
  License: Proprietary — All Rights Reserved (see LICENSE)
-->

<div align="center">

[← Repository Root](../README.md) · [Documentation Index](README.md) · [Installation](INSTALLATION.md) · [Mathematics & Physics](MATHEMATICS_AND_PHYSICS.md) · [Hotel Workflows](HOTEL_SERVICE_WORKFLOWS.md)

</div>

---

# Simulation Architecture & Technical Reference

This document details the software architecture, 12 modular ROS 2 Jazzy packages, Gazebo Harmonic 3D physics world topology, sensor fusion pipeline, autonomous hospitality workflows, and ROS topic contracts inside the **Commercial Hotel Serving Robot v1 Simulation Platform**.

---

## 1. ROS 2 Simulation Package Architecture

All physical hardware drivers, microcontroller firmware, and physical interface scripts are decoupled cleanly; the repository exclusively provides 12 self-contained ROS 2 simulation packages:

| Package | Build Type | Core Simulation Responsibility |
| :--- | :--- | :--- |
| `nammy_description` | `ament_cmake` | 1:1 SolidWorks CAD URDF/Xacro (`1.626 m × 0.806 m × 0.581 m`), STL chassis/tray/wheel meshes, Gazebo Harmonic sensor & DiffDrive plugins, `view_robot.launch.py`. |
| `nammy_gazebo` | `ament_cmake` | 6-floor `grand_luxury_hotel.sdf` world, bundled `nammy_robot` SDF, 9 gourmet/hospitality/obstacle models + `fuel_props`, `ros_gz_bridge.yaml`, `hotel_world`, `hotel_explore`, `hotel_nav` launches, Floor-2 canonical maps. |
| `nammy_bringup` | `ament_cmake` | EKF sensor fusion configuration (`ekf.yaml`), baseline navigation & SLAM simulation parameters. |
| `nammy_mapping` | `ament_cmake` | Ceres-backed async `slam_toolbox_sim_params.yaml`, RViz mapping profile, map saving helper. |
| `nammy_exploration` | `ament_cmake` | Autonomous Yamauchi clustered Frontier Explorer (`frontier_explorer.py`) with directional frontier scoring, automatic dock return & `map_saver_cli`. |
| `nammy_navigation` | `ament_cmake` + Qt5 | Custom RViz2 C++ panel plugins (`CameraPanel`, `DockingStationPanel`, `ClockDirectionWidget`), `nav2_sim_params.yaml`, `hotel_docking_server.py`, `hotel_food_service_director.py`, `sim_ultrasonic_battery_node.py`. |
| `nammy_camera` | `ament_python` | CPU-optimized `sim_hotel_vision_node.py` running OpenCV HOG + calibrated HSV/contour segmentation on `/camera/image_raw` -> `/camera/image_segmented` + `/vision/hotel_summary`. |
| `nammy_sonar` | `ament_python` | `sonar_fusion_node.py` fusing 4 directional ultrasonic `Range` cones (`front`, `left`, `right`, `rear`) into `PointCloud2` obstacle costmap (`/sonar/obstacle_cloud`) & emergency reflex boolean. |
| `nammy_led` | `ament_python` | Pure-simulation optical state machine (`led_controller_node`) mapping robot status & alerts to color/animation state messages (`/nammy/led/status`). |
| `nammy_touch_button` | `ament_python` | Guest delivery acknowledgment / touch button simulation node publishing delivery confirmation & audio/LED feedback. |
| `nammy_audio` | `ament_python` | Simulation chime & hospitality announcement engine using standard desktop PulseAudio/ALSA (`sounds/*.wav`). |
| `nammy_teleop` | `ament_python` | Clean ROS 2 keyboard velocity teleoperation controller publishing `geometry_msgs/Twist` on `/cmd_vel`. |

---

## 2. Simulated Robot Kinematics & Sensor Plugins

Represented at **1:1 real physical dimensions** in REP-103 (`+X` forward, `+Y` left, `+Z` up):

- **Envelope:** `0.806 m (L) × 0.581 m (W) × 1.626 m (H)`
- **Differential Drive:** `0.380 m` wheel separation (`left_wheel_joint`, `right_wheel_joint`), `0.050 m` wheel radius (`50 Hz` odometry publisher)
- **Dual Serving Trays:**
  - `upper_tray_link`: `x = 0.3215 m`, inner deck tracking `z = 1.0620 m` (world Floor 2 `z = 3.625 m + 1.0620 m`)
  - `lower_tray_link`: `x = 0.3215 m`, inner deck tracking `z = 0.7812 m`
- **Virtual Sensors (`gz-sim` + `ros_gz_bridge`):**
  - `sim_lidar_2d` (`laser_frame`): 360° GPU LiDAR, `720 beams @ 10 Hz`, `0.12 m – 12.0 m` (`visibility_mask=2`) -> `/scan`
  - `sim_imu_sensor` (`imu_link`): `50 Hz` 9-axis orientation & angular velocity -> `/imu/data`
  - `sim_chest_camera` (`camera_optical_frame`): `640×480 @ 15 Hz`, `60° FOV` -> `/camera/image_raw`
  - `4× Ultrasonic Cones` (`sim_ultrasonic_battery_node`): sampled across bumper offsets (`0°`, `+30°`, `-30°`, `180°`, `15°` cone FOV) -> `/sonar/{front,left,right,rear}`

---

## 3. Data Flow & Autonomy Pipeline

```mermaid
flowchart LR
    GZ["Gazebo Harmonic (grand_luxury_hotel_world)"] -->|"/odom + /imu/data"| EKF["robot_localization EKF (30 Hz)"]
    EKF -->|"TF (odom -> base_footprint) + /odometry/filtered"| LOC["slam_toolbox / AMCL (TF: map -> odom)"]
    GZ -->|"/scan"| LOC
    GZ -->|"/scan"| NAV2["Nav2 DWB + Navfn A* Costmaps"]
    GZ -->|"/scan"| SB["sim_ultrasonic_battery_node"]
    SB -->|"/sonar/{front,left,right,rear}"| SF["sonar_fusion_node -> /sonar/obstacle_cloud"]
    SF --> NAV2
    LOC --> NAV2
    NAV2 -->|"/cmd_vel"| GZ
    GZ -->|"/camera/image_raw"| CAM["sim_hotel_vision_node -> /camera/image_segmented + /vision/hotel_summary"]
    DIR["hotel_food_service_director (50 Hz Tray Pose Lock + Cart Spawn)"] -->|"set_pose_vector"| GZ
    DIR --> DOCK["hotel_docking_server (12 Hz Closed-Loop Align)"]
    DIR --> HRI["led_controller / touch_button / audio_player"]
    CAM --> RVIZ["RViz2 C++/Qt5 Panels (CameraPanel + DockingStationPanel)"]
    DOCK --> RVIZ
```

---

## 4. Gazebo Environment & Gourmet Hospitality Models (`nammy_gazebo`)

- **World:** Floor 2 Dining & Service Suite (`807.0 m²` fully enclosed glass-curtain suite at `z = 3.625 m`) inside `grand_luxury_hotel.sdf`.
- **Destinations (`maps/hotel_destinations_gazebo.json`):**
  - `dock`: `(0.00, 0.00, 0.00 rad)` — **Home Charging Dock**
  - `kitchen`: `(0.85, -1.32, -1.571 rad)` — **Chef's Kitchen Pass (`f2_kitchen_prep_counter`)**
  - `table_1` – `table_6`: North-East Banquet, North-West Bistro, Garden Alcove, Executive VIP Marble Round, South Banquet Salon, South Bistro Window — each with inward-oriented seating facing seated guest actors.
- **Custom Multi-Course SDF Models (`src/nammy_gazebo/models/`):**
  - `kitchen_prep_counter`, `order_t1_steak_feast`, `order_t2_coffee_pastry`, `order_t3_bagel_brunch`, `order_t4_vip_cloche`, `order_t5_salad_carafe`, `order_t6_cake_refreshment`, `bussing_cleared_stack`, `hotel_luggage_cart`, plus self-contained `fuel_props` and bundled `nammy_robot`.

---

## 5. Key ROS 2 Topics Reference

| Topic | Message Type | Description |
| :--- | :--- | :--- |
| `/cmd_vel` | `geometry_msgs/msg/Twist` | Differential drive velocity command (`Nav2` / `hotel_docking_server` / teleop) |
| `/odometry/filtered` | `nav_msgs/msg/Odometry` | EKF-fused wheel odometry + IMU state estimate |
| `/scan` | `sensor_msgs/msg/LaserScan` | 720-beam 360° simulated 2D laser scan |
| `/camera/image_segmented` | `sensor_msgs/msg/Image` | Annotated live camera feed with Guest/Dining/Cart bounding boxes & distances |
| `/vision/hotel_summary` | `std_msgs/msg/String` | JSON summary consumed live by RViz2 `CameraPanel` |
| `/sonar/obstacle_cloud` | `sensor_msgs/msg/PointCloud2` | Fused 4-cone ultrasonic safety shield obstacle points |
| `/battery_state` | `sensor_msgs/msg/BatteryState` | Virtual 24V 30Ah battery state-of-charge & dock fast-charge telemetry |
| `/hotel_service/status` | `std_msgs/msg/String` | Mission state (`DOCKED`, `NAVIGATING`, `FINE_ALIGNING`, `EMERGENCY_STOP`, `ARRIVED_AT_TABLE`) |
| `/docking/command` | `std_msgs/msg/String` | Command dispatcher (`dock`, `undock`, `table_1`..`table_6`, `kitchen`, `patrol`) |
| `/nammy/goal_pose` | `geometry_msgs/msg/PoseStamped` | Custom map-coordinate dispatch (e.g., Dish Bussing pickup pin) |
| `/v2/elevator/command` *(v2)* | `std_msgs/msg/String` (JSON) | Elevator call, open/close doors & target floor command (`v2_elevator_controller.py`) |
| `/v2/elevator/state` *(v2)* | `std_msgs/msg/String` (JSON) | Live cabin floor, height, door positions & leveling settle telemetry |
| `/v2/multimap/switch` *(v2)* | `std_msgs/msg/String` (JSON) | Triggers atomic `/map_server/load_map`, costmap reset & AMCL re-seed (`v2_multimap_manager.py`) |
| `/v2/multimap/status` *(v2)* | `std_msgs/msg/String` (JSON) | Reports active floor map name & transition confirmation |
| `/vision/projected_markers` *(v2)* | `visualization_msgs/msg/MarkerArray` | 3D camera frustum wireframe & floating detection labels in RViz2 |
| `/vision/projected_points` *(v2)* | `sensor_msgs/msg/PointCloud2` | Floor-projected RGB camera overlay on the active map plane |
| `/vision/projected_image_cloud` *(v2)* | `sensor_msgs/msg/PointCloud2` | True-color floating 3D AR camera projection screen in `navigation_v2.rviz` |

---

*Copyright (c) 2026 Naman Harshwal. All Rights Reserved. | Hardware, Design & Roboroid Owner: Rajkumar Rao.*

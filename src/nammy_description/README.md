<!--
  Commercial Hotel Serving Robot v1 — Autonomous Gazebo & ROS 2 Simulation
  Copyright (c) 2026 Naman Harshwal. All Rights Reserved.
  Lead Robotics, Software & Simulation Developer : Naman Harshwal <namanharshwal@gmail.com>
  Hardware, Mechanical Design & Roboroid Owner   : Rajkumar Rao
  License: Proprietary — All Rights Reserved (see LICENSE)
-->

# `nammy_description` — Digital 3D Robot Blueprint & Mechanical Model

> **Plain-English Summary (For Zero Robotics Background):**  
> Before a robot can navigate a hotel dining floor—or even appear inside a simulator—the software needs an exact 3D blueprint of the robot's body. `nammy_description` is that digital tape measure and architectural blueprint. It tells ROS 2 and Gazebo the robot's exact height (`1.626 m`), width (`0.581 m`), length (`0.806 m`), mass (`57.93 kg`), wheel placement, dual serving tray heights, and where every sensor (LiDAR scanner, chest camera, IMU, and 4 ultrasonic bumpers) is bolted onto the frame.

---

## 1. Hotel Service Role & Plain-English Analogy

Think of `nammy_description` like a **custom-tailored hotel floorplan suit**:
- **Collision Protection Around Dining Tables:** Because every link and bumper radius (`0.42 m` planning footprint) is accurately modeled from real 1:1 dimensions, the navigation planner knows precisely how tightly Nammy can squeeze between Table 4 (VIP Marble Round) and neighboring chairs without brushing tablecloths.
- **Exact Sensor Line-of-Sight:** The 360-degree LiDAR sits low on the front-lower chassis (`z = 0.168 m`) to catch chair legs and low luggage carts, while the chest RGB camera (`z = 1.312 m`) sits near human table-height to see standing hotel guests and room-service corridors.
- **Dual-Tray Loading Geometry:** The lower tray (`z = 0.775 m`) and upper tray (`z = 1.056 m`) are mathematically anchored in front of the torso (`+X = +0.3215 m` in Gazebo tray alignment) so heavy dishes stay close to the support footprint inside the chassis.

---

## 2. How Real Robot Body vs. Digital Twin Compare

| Mechanical Element | Real Physical Serving Robot | Simulation (`nammy_description`) |
|---|---|---|
| **Chassis & Fairings** | Powder-coated steel baseplate, polymer outer shell, pearl-white head/crimson apron, chrome fasteners | High-detail 3D `.STL` meshes (`meshes/*.STL`) + primitive bounding collision boxes |
| **Drive Train** | Two independent brushless/brushed DC traction wheels + 4 swivel caster wheels | Differential-drive `left_wheel_joint` & `right_wheel_joint` (`radius = 0.050 m`, `track = 0.380 m`) + passive 4-corner casters (`caster_{fl,fr,rl,rr}_link`) |
| **Tray Columns** | Brushed metal brackets supporting two laminated food trays (`0.521 m` wide) | Fixed URDF joints (`lower_tray_link`, `upper_tray_link`, `tray_brackets_link`) matched to Gazebo tray drop-off offsets |
| **Coordinate Transforms** | Fixed physical mounting screws between sensor housings and wheelbase | Mathematical `TF2` transform tree (`base_footprint → base_link → laser_frame / imu_link / camera_link / sonar_*`) computed at runtime by `robot_state_publisher` |

---

## 3. Physics, Geometry & Rigid-Body Math

All frames obey the robotics standard **REP-103** convention: **`+X` Forward, `+Y` Left, `+Z` Up**.

### 3.1 Root Footprint & Mass Properties
- **Overall Envelope:** `0.806 m` (Length incl. trays) × `0.581 m` (Width) × `1.626 m` (Height)
- **Ground Anchor (`base_footprint` → `base_link`):** Offset `z = +0.0500 m` (wheel radius `r = 0.050 m`, wheel diameter `0.100 m`, track width `b = 0.380 m` with left wheel at `y = +0.190 m` and right wheel at `y = -0.190 m`)
- **Complete Assembled Gazebo Robot Mass:** `57.93 kg` with Center of Mass at `(-0.0097, -0.000013, 0.7665) m` and principal moments `(Ixx = 13.13, Iyy = 13.63, Izz = 2.16) kg·m²`

### 3.2 Differential-Drive Odometry & Wheel Angle Integration (Used in Standalone Mode)
When running `rviz_robot_simulator.py` directly from this package (without Gazebo), the node integrates commanded chassis speeds `(v, ω)` into wheel angles `(θ_L, θ_R)` and robot pose `(x, y, ψ)`:

```text
v_left  = v - ω · (0.380 / 2) = v - 0.190 · ω      [m/s]
v_right = v + ω · (0.380 / 2) = v + 0.190 · ω      [m/s]

θ_L(t + Δt) = θ_L(t) + (v_left  / 0.050) · Δt      [rad]
θ_R(t + Δt) = θ_R(t) + (v_right / 0.050) · Δt      [rad]
```

And every 3D point `p_sensor` seen by the LiDAR at `(0.215, 0.0, 0.168) m` is mapped into the floor frame `base_footprint` via homogeneous transform:

```text
p_footprint = T_footprint_base · T_base_lidar · p_sensor
```

---

## 4. Package Structure (`src/nammy_description`)

| Path | Role |
|---|---|
| `urdf/nammy_robot.urdf.xacro` | Parametric 1:1 robot description macro defining 20+ structural links, wheel joints, caster geometry, mass/inertia tensors, and REP-103 sensor mounts |
| `meshes/*.STL` (22 STL meshes) | Exact 3D visual geometry: `base_link.STL`, `red_torso_link.STL`, `head_link.STL`, `head_visor_link.STL`, `chest_display_link.STL`, `lower_tray_link.STL`, `upper_tray_link.STL`, `tray_brackets_link.STL`, `left_wheel_link.STL`, `right_wheel_link.STL`, `caster_{fl,fr,rl,rr}_link.STL`, `lidar_link.STL`, `camera_link.STL`, `ultrasonic*.STL`, `led_underglow_link.STL`, `chassis_belly_link.STL`, `mounts_black_link.STL`, `metal_hardware_link.STL`, `fasteners_chrome_link.STL` |
| `config/joint_names.yaml` | Wheel and structural joint names published by joint state publishers |
| `launch/view_robot.launch.py` | Standalone 1:1 RViz2 previewer (`mode:=auto\|sim\|live`, `use_gui:=false\|true`, `sim_scan:=true\|false`) |
| `scripts/rviz_robot_simulator.py` | Kinematic simulator publishing `odom → base_footprint` TF, `/odom`, `/joint_states`, simulated room `/scan`, and `/nammy/sim_dimensions` 3D callout boxes |
| `rviz/{view_robot,mapping,navigation}.rviz` | Pre-configured RViz2 visual workspace profiles |

---

## 5. Beginner Quick Commands

```bash
# Inspect the 1:1 robot model standalone in RViz2 (with synthetic room scan & wireframe callouts)
ros2 launch nammy_description view_robot.launch.py mode:=sim

# Launch with interactive wheel joint sliders
ros2 launch nammy_description view_robot.launch.py mode:=sim use_gui:=true
```

### Related Documentation
- Full Kinematics, Inertia & Slosh Physics -> [`docs/MATHEMATICS_AND_PHYSICS.md`](../../docs/MATHEMATICS_AND_PHYSICS.md)
- Master Repository Guide -> [`README.md`](../../README.md)

---

<div align="center">

**Copyright © 2026 Naman Harshwal. All Rights Reserved.**  
*Software, Autonomy & Simulation Developer: **Naman Harshwal*** · *Hardware, Design Engineer & Owner of Roboroid: **Rajkumar Rao***

</div>

<div align="center">

# Commercial Hotel Serving Robot v1 — Autonomous Gazebo & ROS 2 Simulation

**End-to-End Autonomous Hospitality Simulation & Engineering Reference: Beginner-to-Advanced Guide Covering Motion Kinematics, Spill-Safe Physics, SLAM & Navigation Math, Real-vs-Simulation Digital Twin Architecture, Multi-Course Dining Service & Per-Package Documentation**

[![Ubuntu](https://img.shields.io/badge/Ubuntu-24.04_LTS_(Noble)-E95420?logo=ubuntu&logoColor=white)](docs/INSTALLATION.md)
[![ROS 2](https://img.shields.io/badge/ROS_2-Jazzy_Jalisco-22314E?logo=ros&logoColor=white)](docs/INSTALLATION.md)
[![Gazebo](https://img.shields.io/badge/Gazebo-Harmonic_8.15-F58113?logo=gazebo&logoColor=white)](docs/ARCHITECTURE.md)
[![Intel Core i5 Verified](https://img.shields.io/badge/Verified-Intel_Core_i5_Ubuntu_24.04-0071C5?logo=intel&logoColor=white)](scripts/install_ubuntu24_sim.sh)
[![License](https://img.shields.io/badge/License-Proprietary_All_Rights_Reserved-111827)](LICENSE)
[![Security](https://img.shields.io/badge/Security-Hardened_%26_No_Hardware_Config-059669)](SECURITY.md)

</div>

---

## Table of Contents

1. [Live Simulation Demonstration & Visual Walkthrough](#live-simulation-demonstration)
2. [System Credits, Ownership & Strict Security Policy](#system-credits-ownership--security-notice)
3. [Part 1 — Complete Beginner's Guide (Zero Robotics Background Needed)](#part-1--complete-beginners-guide-zero-robotics-background-needed)
4. [Part 2 — Real Physical Serving Robot vs. Simulation Digital Twin](#part-2--real-physical-serving-robot-vs-simulation-digital-twin)
5. [Part 3 — Complete Movement Physics, Kinematics & Mathematics](#part-3--complete-movement-physics-kinematics--mathematics)
6. [Part 4 — Simulation Hotel World, Food Models & Verified Shift Telemetry](#part-4--simulation-hotel-world-food-models--verified-shift-telemetry)
7. [Part 5 — Complete Package & Folder README Directory](#part-5--complete-package--folder-readme-directory)
8. [Part 6 — Ubuntu 24.04 Setup, Verification & Launch Commands](#part-6--ubuntu-2404-setup-verification--launch-commands)
9. [Complete Repository Layout](#repository-layout)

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
  - Strictly **simulation-only**: **Zero physical hardware configurations**, microcontroller firmware, real motor driver configs, pinouts, or secret credentials exist anywhere in this repository ([`SECURITY.md`](SECURITY.md)). Real-robot architecture is explained strictly at the conceptual systems level.

---

## Part 1 — Complete Beginner's Guide (Zero Robotics Background Needed)

> **Never touched ROS, Gazebo, or robotics before? Read this first.** By the end of Part 1 you will understand every moving part inside this repository like a seasoned systems engineer.

### 1.1 What Problem Does an Autonomous Hotel Serving Robot Solve?
Imagine working as a luxury hotel server carrying heavy steak plates and tall cappuccino flutes across a sprawling `807 m²` dining room with six table zones, narrow sofa aisles, walking guests, glass entrances, and parked bellhop luggage carts—without spilling a drop. **Nammy (Commercial Hotel Serving Robot v1)** automates this end-to-end restaurant logistics loop cleanly, quietly, and reliably:
- **Zero Spills:** Smooth acceleration limits keep soup bowls and glasses calm around every corner.
- **Zero Collisions:** Laser beams, sound-wave cones, and chest camera AI watch corridors simultaneously.
- **Zero Human Babysitting:** Maps an unknown room alone, queues dishes at the Chef's Kitchen Pass, serves Tables 1 through 6, busses dirty dish stacks back to dishwashing, and parks itself onto its wireless charging dock at the end of shift.

### 1.2 The Four Software Building Blocks Explained Simply

| Tool Name | Plain-English Analogy | What It Actually Does |
|---|---|---|
| **1. Robot Blueprint (`URDF / Xacro`)** | **The Robot's Architectural Tape Measure** | Tells software the exact shape, weight (`57.93 kg`), wheel positions, shelf heights, and where sensors sit on Nammy (`nammy_description`) |
| **2. Gazebo Harmonic (3D Simulator)** | **The Virtual Luxury Hotel Stage + Laws of Gravity** | Simulates gravity, floor friction, solid walls, perimeter glass walls, diners, lighting, food trays, and raw sensor beams `200 times per second` (`nammy_gazebo`) |
| **3. ROS 2 Jazzy (Communication Spine)** | **The Hotel's Radio & Kitchen Ticket Network** | Lets small specialist programs (**Nodes**—one for vision, one for wheels, one for mapping, one for music chimes) exchange standardized messages (**Topics**, **Services**, **Actions**) |
| **4. RViz2 (Operator Dashboard)** | **The Robot's "X-Ray Brain View"** | Shows what *Nammy believes*: its black-and-white floorplan map, bright safety buffer zones around tables, laser rays hitting walls, green planned paths, camera HUD boxes, and docking controls |

### 1.3 How ROS 2 Messages Flow Inside This Hotel Shift
Instead of writing one giant fragile computer program, ROS 2 splits Nammy into cooperating **Nodes**:

```text
  [Gazebo Hotel Physics World]  ──(laser, camera, imu, wheels)──► [ros_gz_bridge]
                                                                          │
        ┌─────────────────────────────────────────────────────────────────┘
        ▼
  [EKF Fusion (/odometry/filtered)] ──► [AMCL / SLAM Toolbox] ──► [Nav2 Planner + DWB]
                                                                          │
  [4-Cone Ultrasonic Shield + Chest Vision AI] ────► [Safety Costmap] ────┤
                                                                          ▼
  [Food Service Director + Docking Server] ──► [/cmd_vel] ──► [Left & Right Wheels]
                                                    │
                                                    └──► [RGB LEDs + Chimes + Touch HRI]
```

> Deeper walkthrough of every coordinate & hospitality workflow: [`docs/HOTEL_SERVICE_WORKFLOWS.md`](docs/HOTEL_SERVICE_WORKFLOWS.md) & [`docs/ARCHITECTURE.md`](docs/ARCHITECTURE.md).

---

## Part 2 — Real Physical Serving Robot vs. Simulation Digital Twin

A professional robotics stack runs the **exact same autonomy, localization, planning, vision, and docking algorithms** in simulation that run aboard the physical hotel robot—only the lowest hardware layer differs.

| Subsystem | How the Real Physical Robot Works *(Conceptual)* | How This Simulation Mirrors It (`Commercial-Hotel-Serving-Robot-v1-Simulation`) | Package |
|---|---|---|---|
| **Drivetrain** | Twin DC traction motors with quadrature wheel encoders + 4 passive corner swivel casters | Gazebo `DiffDrive` physics plugin (`r = 0.050 m`, `b = 0.380 m`) + 4 passive corner casters | `nammy_description`, `nammy_gazebo` |
| **Onboard Compute** | Embedded workstation executing Linux + ROS 2 navigation, vision, & audio nodes | Runs directly on your Ubuntu 24.04 desktop (verified on Intel Core i5) with `use_sim_time:=true` | Workspace root |
| **360° Primary LiDAR** | Spinning optical laser rangefinder scanning floor-level obstacles & tables | Gazebo GPU raycast 2D `LaserScan` (`0.12–12.0 m`) on `/scan` (`z = 0.168 m`) | `nammy_gazebo`, `nammy_mapping` |
| **9-Axis IMU** | Solid-state MEMS gyroscope + accelerometer tracking heading & turns | Gazebo `Imu` system publishing `/imu/data` fused with wheel `/odom` at `30 Hz` EKF | `nammy_bringup` (`ekf.yaml`) |
| **4-Channel Ultrasonic Shield** | 4 bumper acoustic transducers (`0°, ±30°, 180°`) catching clear glass doors & low curbs | `sim_ultrasonic_battery_node` + `sonar_fusion_node` synthesizing `15°` cones & `< 0.15 m` emergency brake | `nammy_sonar`, `nammy_navigation` |
| **Chest RGB Camera** | Wide-angle chest camera observing corridors & standing/seated diners (`z = 1.312 m`) | Gazebo OGRE2 pinhole RGB camera + OpenCV HOG/HSV `sim_hotel_vision_node` (`/camera/image_segmented`) | `nammy_camera` |
| **Dual Serving Trays** | Heavy-duty upper & lower tray shelves carrying ceramic plates & glassware | `upper_tray_link` (`z = 1.062 m`) & `lower_tray_link` (`z = 0.781 m`) synchronized at `50 Hz` quaternion pose | `nammy_navigation` |
| **Guest Touch Interface** | Capacitive/tactile delivery confirmation button on head/torso | `touch_button_node` tap (`< 1.5 s`) & hold (`≥ 1.5 s`) state machine triggered via ROS events & fail-safe timer | `nammy_touch_button` |
| **Status Lighting & Voice** | Addressable perimeter RGB LEDs & internal chest speaker amplifiers | `led_controller_node` (`UInt8MultiArray` color states) & `audio_player_node` (`paplay`/`aplay` chimes + TTS) | `nammy_led`, `nammy_audio` |
| **Battery & Charging Dock** | 24V lithium iron phosphate (`LiFePO₄`) smart pack & dock contact pads | Simulated `24V 30.0 Ah` `/battery_state`: discharges proportional to speed, charges `+4.20 A` (`27.65 V`) when `DOCKED` | `nammy_navigation` |

> Full 12-subsystem conceptual breakdown: [**`docs/REAL_VS_SIMULATION.md`**](docs/REAL_VS_SIMULATION.md).

---

## Part 3 — Complete Movement Physics, Kinematics & Mathematics

> Every formula below reflects the **exact calibrated constants** compiled inside this repository's URDF/SDF models, YAML configs, and Python/C++ nodes. Full step-by-step derivations live in [**`docs/MATHEMATICS_AND_PHYSICS.md`**](docs/MATHEMATICS_AND_PHYSICS.md).

### 3.1 Physical Geometry, Mass, Inertia & Liquid-Stability Physics
- **Overall Envelope (`nammy_robot.urdf.xacro`):** `0.806 m (L, incl. trays) × 0.581 m (W) × 1.626 m (H)`
- **Drivetrain Geometry:** Wheel radius **`r = 0.050 m`** (`100 mm` diameter), Wheel track width **`b = 0.380 m`** (`y_L = +0.190 m`, `y_R = -0.190 m`, half-track `b/2 = 0.190 m`)
- **Rigid-Body Mass & Moment of Inertia (`nammy_robot/model.sdf`):**
  - Total mass **`m = 57.93 kg`** (`W = m · g = 567.7 N` at `g = 9.80 m/s²`)
  - Center of Mass **`(x_com, y_com, z_com) = (-0.0097, -0.000013, 0.7665) m`**
  - Principal Inertia Tensor: **`I_xx = 13.13`**, **`I_yy = 13.63`**, **`I_zz = 2.16 kg·m²`**
  - Serving Tray Shelf Heights (`+0.3215 m` forward offset): **Lower Tray `z_low = 0.7812 m`**, **Upper Tray `z_up = 1.0620 m`** (`URDF base shelves: 0.775 m & 1.056 m`)

#### Anti-Slosh & Anti-Tipping Guarantees
For a glass of water, coffee, or plated soup on a rigid tray experiencing horizontal acceleration `a_horiz`, the free surface tilts by angle `θ_slosh`:

```text
tan(θ_slosh) = a_horiz / g
```

| Safety Metric | Formula | Calibrated Simulation Bound | Hospitality Result |
|---|---|---|---|
| **Linear Accel / Decel Limit** | `θ_pitch = arctan(\|a_x\| / 9.80)` | `acc_lim_x = 0.40 m/s²`, `decel_lim_x = -0.45 m/s²` | Peak liquid tilt **≤ `2.63°`** (zero slosh) |
| **Cornering Centripetal Accel** | `a_c = v · ω = v² / R_turn` | `max_vel_x = 0.34 m/s`, `max_vel_theta = 0.90 rad/s` | Peak lateral accel **≤ `0.31 m/s²`** (`1.8°`) |
| **Static Tipping Threshold** | `a_tip = g · (d_support / h_com)` | Half-track `0.190 m` at `z_com = 0.767 m` -> `a_tip ≈ 2.43 m/s²`; fore-aft `> 3.5 m/s²` | **`> 5× – 8×` safety margin** under peak Nav2 braking |
| **Gazebo Physics Step (`Δt`)** | `grand_luxury_hotel.sdf` | `Δt = 0.005 s` (`200 Hz`, `RTF = 1.0`) | Zero high-frequency chassis vibration |

---

### 3.2 Differential-Drive Kinematics & Instantaneous Center of Curvature (`ICC`)
Nammy steers smoothly in the floor plane using two parallel drive wheels `(ω_L, ω_R)` without needing automotive steering knuckles:

#### Forward Kinematics (Wheels → Robot Velocity)
```text
v_left  = r · ω_L = 0.050 · ω_L                  v_right = r · ω_R = 0.050 · ω_R

Linear Velocity:    v = (v_right + v_left) / 2   = (0.050 / 2) · (ω_R + ω_L)          [m/s]
Angular Velocity:   ω = (v_right - v_left) / b   = (0.050 / 0.380) · (ω_R - ω_L)      [rad/s]
```

#### Inverse Kinematics (Nav2 `/cmd_vel` `(v, ω)` → Wheel Speeds)
```text
v_L = v - ω · (b / 2) = v - 0.190 · ω      ⇒  ω_L = (v - 0.190 · ω) / 0.050   [rad/s]
v_R = v + ω · (b / 2) = v + 0.190 · ω      ⇒  ω_R = (v + 0.190 · ω) / 0.050   [rad/s]
```

#### Turning Geometry (`ICC`) & Pose Odometry Integration
- Turning Radius: **`R_ICC = v / ω`** (when `v = 0` and `ω ≠ 0`, `R_ICC = 0`: pure zero-radius pivot inside dining aisles!).
- Midpoint Runge-Kutta Planar Pose Integration over timestep `Δt`:

```text
ψ_{k+1} = wrap_pi(ψ_k + ω · Δt)
x_{k+1} = x_k + v · cos(ψ_k + ½ · ω · Δt) · Δt
y_{k+1} = y_k + v · sin(ψ_k + ½ · ω · Δt) · Δt
```

- Manual Keyboard Coupling (`nammy_teleop`): `ω_preset = v_preset / 0.190` across 5 speed gears (`0.05, 0.12, 0.20, 0.32, 0.45 m/s`) protected by a `0.20 s` dead-man hold timeout.

---

### 3.3 Rigid-Body `SE(3)` Transforms, Quaternions & `50 Hz` Tray Dish Kinematics
Instead of Euler angles (which suffer from singularities near `±90°`), ROS 2 and Gazebo represent 3D rotations using unit quaternions **`q = (q_x, q_y, q_z, q_w)`** with `‖q‖ = 1`. For planar yaw `ψ` about the vertical `+Z` axis:

```text
q(ψ) = [ 0,  0,  sin(ψ / 2),  cos(ψ / 2) ]       and conversely:  ψ = atan2(2(q_w q_z + q_x q_y), 1 - 2(q_y² + q_z²))
```

Every `20 ms` (`50 Hz`), [`hotel_food_service_director.py`](src/nammy_navigation/scripts/hotel_food_service_director.py) locks carried meal props rigidly onto the robot's upper (`z = 1.0620 m`) and lower (`z = 0.7812 m`) trays (`x = +0.3215 m`) using Rodrigues quaternion vector rotation `R(q_r) · p_local` and Hamilton quaternion multiplication `q_r ⊗ q_local`:

```text
p_dish(t) = p_robot(t) + p_local + 2·q_w·(q_v × p_local) + 2·(q_v × (q_v × p_local))
q_dish(t) = q_robot(t) ⊗ q_local
```

Sent asynchronously at `50 Hz` to Gazebo's `/world/grand_luxury_hotel_world/set_pose_vector`.

---

### 3.4 `30 Hz` Extended Kalman Filter (`robot_localization` in [`ekf.yaml`](src/nammy_bringup/config/ekf.yaml))
Runs at **`30.0 Hz`** (`two_d_mode: true`, suppressing false 3D gravity/pitch leakage onto a flat floor) to fuse raw wheel odometry (`/odom`) and gyroscope orientation (`/imu/data`):

```text
Prediction:   x̂_{k|k-1} = F(Δt)·x̂_{k-1|k-1},     P_{k|k-1} = F·P·F^T + Q
Kalman Gain:  K_k = P_{k|k-1}·H^T · (H·P_{k|k-1}·H^T + R)^{-1}
Update:       x̂_{k|k} = x̂_{k|k-1} + K_k · (z_k - H·x̂_{k|k-1})
```

- **Wheel Twist Covariances (`odom0`):** `v_x = 0.05` (tracks forward speed tightly), `v_y = 0.005` (non-holonomic zero sideways slide), `ω_z = 0.20` (trusts wheels less on marble turn slip).
- **IMU Precision Weights (`imu0`):** `yaw = 0.01`, `v_yaw = 0.01`, `remove_gravitational_acceleration = true` -> eliminates heading drift across full restaurant shifts.

---

### 3.5 Mapping & Frontier Exploration Mathematics (`nammy_mapping` & `nammy_exploration`)
- **Log-Odds Bayesian Grid (`0.05 m` resolution, `675 × 517` cells, `807.0 m²`):**
  Every `LaserScan` beam (`0.12 – 12.0 m`) updates pixel log-odds `l_t(m_i) = ln(P / (1 - P))` (`PGM` world map mapping: `x = -8.900 + px·0.05`, `y = -9.908 + (517 - 1 - py)·0.05`).
- **Non-Linear Ceres Pose-Graph Optimization ([`slam_toolbox_sim_params.yaml`](src/nammy_mapping/config/slam_toolbox_sim_params.yaml)):**
  Uses `SPARSE_NORMAL_CHOLESKY`, `SCHUR_JACOBI`, and `LEVENBERG_MARQUARDT` (`minimum_travel_distance = 0.08 m`, `heading = 0.035 rad`, buffer `70` scans, fine correlation resolution `0.01 m`, loop closure radius `6.0 m`, threshold `0.30`).
- **Yamauchi Frontier Discovery & Utility Equation ([`frontier_explorer.py`](src/nammy_exploration/scripts/frontier_explorer.py)):**
  Extracts `safe_free ∩ dilate(unknown)` (`min_size = 3` cells; splits huge clusters `> 45` cells into `4..12` angular bins; skips already-inspected cells `< 0.55 m` within `< 60°`) and ranks destinations by:

```text
Score(c) = ( size(c) · 2.5 ) / [ (1.0 + 1.2 · d) · (1.0 + 3.0 · (Δθ / π)²) ]
```

> Verified Phase A output: **`44 / 44` frontiers cleared**, **`807.0 m²` mapped**, **`0` recoveries**, **`2.6 cm / 2.0°`** dock return!

---

### 3.6 Navigation, Costmap Safety, DWB & `12 Hz` Closed-Loop Docking (`nammy_navigation`)
1. **AMCL Localization (`DifferentialMotionModel` + `LikelihoodField`):**
   `300 – 1,500` particles (`180` beams, `z_hit = 0.85`, `z_rand = 0.10`, `σ_hit = 0.15 m`, `pf_err = 0.02`, `pf_z = 0.99`) continually lock Nammy onto the Floor-2 map.
2. **Global A\* Planner & Exponential Costmap Buffer:**
   `NavfnPlanner` (`use_astar = true`, `tolerance = 0.35 m`) + `SimpleSmoother` (`500` iterations, `tol = 1e-10`) plan around obstacles inflated smoothly (`robot_radius = 0.42 m`, `inflation_radius = 0.65 m`, `cost_scaling_factor = 5.0`):
   ```text
   cost(d) = exp( -5.0 · (d - 0.42) ) · 252       (pushes routes safely down aisle centerlines)
   ```
3. **DWB Trajectory Rollout Scoring (`15.0 Hz`, `800` trajectories = `20 v_x × 40 v_θ` over `1.7 s`):**
   ```text
   TotalScore = 32.0·PathDist + 24.0·PathAlign + 24.0·GoalDist
              + 18.0·RotateToGoal + 16.0·GoalAlign + 0.08·BaseObstacle
   ```
4. **Closed-Loop Precision Table & Dock Alignment ([`hotel_docking_server.py`](src/nammy_navigation/scripts/hotel_docking_server.py), `12.0 Hz`):**
   - **Hysteresis Lock:** Enters Position Lock when `d ≤ 0.045 m` (Dock) / `0.09 m` (Table); unlocks only if `d > tol + 0.035 m`.
   - **Approach Phase (`Phase 1`):** Rotates at `clip(1.6·e_steer, ±0.48)` (`min 0.22 rad/s`) if `|e_steer| > 0.30 rad`; otherwise advances at `clip(0.85·d, 0.10, 0.16) m/s` (backs up gently if overshoot reaches `d ≤ 0.25 m`).
   - **Orientation Lock (`Phase 2`):** Uses **anti-stiction `2-on / 1-off` rotational pulses at `±0.28 rad/s`** once `|e_yaw| ≤ 0.14 rad` until `|e_yaw| ≤ 0.044 rad (2.5°)` holds for `≥ 3` cycles (`0.25 s`).

---

### 3.7 Ultrasonic Safety Cones, Chest Pinhole Vision & Virtual 24V Battery Math
- **4-Channel Ultrasonic Shield (`20 Hz`):** Fuses `15°` (`0.2618 rad`) beams at `0°`, `+30°`, `-30°`, `180°` into `PointCloud2` (`N = 5` points/arc) on `/sonar/obstacle_cloud`; fires hard `Bool` `True` safety brake on `nammy/sonar_safety_stop` at `< 0.15 m`.
- **Pinhole Monocular Vision (`~13 Hz` cap):** Computes guest/table/cart bounding boxes via HOG + HSV + `IoU ≤ 0.35` NMS and projects metric distances via pinhole ratio `Z ≈ K / h_px`:
  `Z_guest ≈ 210.0 / h` (proximity alert `< 1.15 m`), `Z_dining ≈ 145.0 / h`, `Z_cart ≈ 175.0 / h`.
- **Virtual 24V `30.0 Ah` Smart Battery Model (`/battery_state`):**
  ```text
  Charging (`DOCKED`, v < 0.02 m/s):  I = +4.20 A,    V_terminal = 27.65 V (at full 100% / 30.0 Ah)
  Driving Load:                      I = -(1.4 + 4.8·|v| + 2.2·|ω|) A
  ```

---

## Part 4 — Simulation Hotel World, Food Models & Verified Shift Telemetry

### 4.1 Station Map (`maps/hotel_destinations_gazebo.json`)
| Station ID | `(X, Y, Yaw)` in `map` Frame | Role in Service Shift |
|---|---|---|
| `dock` | `(0.00, 0.00, 0.000 rad)` | Home Wireless Charging Station |
| `kitchen` | `(0.85, -1.32, -1.571 rad)` | Chef's Kitchen Pass (`f2_kitchen_prep_counter`) & Sanitizing Mat |
| `table_1` | `(2.80, +1.85, +1.571 rad)` | Table 1 — North-East Banquet Suite (`order_t1_steak_feast`) |
| `table_2` | `(1.55, -3.20, 0.000 rad)` | Table 2 — North-West Bistro (`order_t2_coffee_pastry`) |
| `table_3` | `(7.00, -5.15, -1.571 rad)` | Table 3 — Garden Alcove (`order_t3_bagel_brunch`) |
| `table_4` | `(4.85, 0.00, 0.000 rad)` | Table 4 — Executive VIP Marble Round (`order_t4_vip_cloche`) |
| `table_5` | `(11.50, +1.70, +1.571 rad)` | Table 5 — South Banquet Salon (`order_t5_salad_carafe`) |
| `table_6` | `(10.25, -3.20, 0.000 rad)` | Table 6 — South Bistro Window (`order_t6_cake_refreshment`) |

### 4.2 Verified Shift Telemetry Summary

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
| **Home Charging Dock** | `DOCK` | **1.8 cm · 2.0°** (`Part-2: 2.6 cm / 1.9°`) | `/battery_state`: `27.65 V`, `+4.20 A CHARGING` (`100% / 30.0 Ah`) |

---

## Part 5 — Complete Package & Folder README Directory

**Every single package and folder inside this repository includes its own dedicated `README.md`** written for both beginners and robotics engineers:

### 5.1 System & Deep-Dive Engineering Manuals (`docs/`, `maps/`, `scripts/`)
| Component / Folder | Dedicated Guide | Covers |
|---|---|---|
| **Math & Physics Deep Dive** | [`docs/MATHEMATICS_AND_PHYSICS.md`](docs/MATHEMATICS_AND_PHYSICS.md) | Complete kinematics, dynamics, slosh angle, EKF matrices, Bayes log-odds, Ceres SLAM, AMCL, DWB, closed-loop aligner, sonar & battery equations |
| **Real vs. Simulation Guide** | [`docs/REAL_VS_SIMULATION.md`](docs/REAL_VS_SIMULATION.md) | Zero-jargon robotics/ROS 2 primer + 12-subsystem Real Physical Robot vs. Simulation Digital Twin mapping |
| **Hotel Workflows Manual** | [`docs/HOTEL_SERVICE_WORKFLOWS.md`](docs/HOTEL_SERVICE_WORKFLOWS.md) | Stage-by-stage breakdown of Phase A Exploration + 9-stage Phase B Gourmet Delivery, Cart Detour & Dish Bussing |
| **Documentation Index** | [`docs/README.md`](docs/README.md) | Index of `INSTALLATION.md`, `ARCHITECTURE.md`, deep guides & curated `docs/media/` showcase videos/screenshots |
| **Maps Folder Guide** | [`maps/README.md`](maps/README.md) | Pixel-to-world coordinate math (`675 × 517` @ `0.050 m/px`, origin `[-8.900, -9.908, 0]`) & station JSON coordinate schema |
| **Automation Scripts Guide** | [`scripts/README.md`](scripts/README.md) | Ubuntu 24.04 installer, Fuel downloader, offline verifier, static security auditor & teleop wrapper |

### 5.2 Per-Package ROS 2 `README.md` Directory (`src/*`)
| ROS 2 Package | Dedicated README | Hotel Service Responsibility & Key Mathematics |
|---|---|---|
| **`nammy_description`** | [`src/nammy_description/README.md`](src/nammy_description/README.md) | 1:1 robot blueprint (`0.806 × 0.581 × 1.626 m`), `22` STL meshes, REP-103 transforms & standalone RViz kinematic simulator |
| **`nammy_gazebo`** | [`src/nammy_gazebo/README.md`](src/nammy_gazebo/README.md) | 6-Floor Grand Celeste SDF (`200 Hz` physics), `ros_gz_bridge`, 9 gourmet/cart SDF models & main simulation launchers |
| **`nammy_bringup`** | [`src/nammy_bringup/README.md`](src/nammy_bringup/README.md) | `30 Hz` EKF sensor fusion (`ekf.yaml`: `/odom` + `/imu/data`), baseline templates & waypoint patrol runner |
| **`nammy_mapping`** | [`src/nammy_mapping/README.md`](src/nammy_mapping/README.md) | Online async `slam_toolbox` Ceres pose-graph solver (`0.05 m` grid, loop closure) & `save_map.py` utility |
| **`nammy_exploration`** | [`src/nammy_exploration/README.md`](src/nammy_exploration/README.md) | Yamauchi autonomous frontier clustering, arc splitting, directional utility scoring & dock return |
| **`nammy_navigation`** | [`src/nammy_navigation/README.md`](src/nammy_navigation/README.md) | AMCL, Costmap2D, Navfn A\*, DWB (`15 Hz`), `12 Hz` closed-loop aligner, `50 Hz` tray kinematics, virtual battery/sonar & C++ RViz panels |
| **`nammy_camera`** | [`src/nammy_camera/README.md`](src/nammy_camera/README.md) | OpenCV HOG + HSV segmentation (`IoU ≤ 0.35` NMS) & pinhole metric distance HUD (`sim_hotel_vision_node`) |
| **`nammy_sonar`** | [`src/nammy_sonar/README.md`](src/nammy_sonar/README.md) | 4-channel `15°` ultrasonic arc projection to `PointCloud2` (`20 Hz`) & `< 0.15 m` reflex safety stop |
| **`nammy_led`** | [`src/nammy_led/README.md`](src/nammy_led/README.md) | Hospitality RGB underglow presets (`STANDBY`, `TRANSIT`, `DELIVERY_COMPLETE`, `DOCKING`, `CHARGING`, `ESTOP`) |
| **`nammy_touch_button`** | [`src/nammy_touch_button/README.md`](src/nammy_touch_button/README.md) | Tap vs. `≥ 1.5 s` long-press guest delivery acknowledgment state machine & audio/LED feedback |
| **`nammy_audio`** | [`src/nammy_audio/README.md`](src/nammy_audio/README.md) | Non-blocking `.wav` hospitality chimes (`8` sound assets) & concierge speech logger |
| **`nammy_teleop`** | [`src/nammy_teleop/README.md`](src/nammy_teleop/README.md) | `WASD`/Arrow manual control, `5` spill-safe speed gears (`ω = v / 0.190`), & `0.20 s` dead-man safety brake |

---

## Part 6 — Ubuntu 24.04 Setup, Verification & Launch Commands

> **Fresh Ubuntu 24.04 LTS Step-by-Step Manual:** See [**`docs/INSTALLATION.md`**](docs/INSTALLATION.md) for full instructions starting from OS installation, Intel Core i5 graphics setup, ROS 2 Jazzy + Gazebo Harmonic dependencies, Fuel asset caching, and troubleshooting.

### 6.1 Automated One-Command Install & Build
```bash
sudo apt update && sudo apt install -y git curl
git clone https://github.com/namanharshwal/Commercial-Hotel-Serving-Robot-v1-Simulation.git
cd Commercial-Hotel-Serving-Robot-v1-Simulation
bash scripts/install_ubuntu24_sim.sh
source ~/.bashrc
```

### 6.2 Offline Verification & Static Security Audit
```bash
bash scripts/verify_simulation.sh
```

### 6.3 Simulation Launch Modes
```bash
# 1. Full Multi-Task Food Service + Cart Avoidance + Bussing + Auto-Docking Showcase
ros2 launch nammy_navigation hotel_food_service_showcase.launch.py

# 2. Phase A Autonomous Whole-Room Frontier SLAM Mapping
ros2 launch nammy_gazebo hotel_explore.launch.py

# 3. Interactive Navigation + Custom RViz2 Docking & Food Panels (AMCL or SLAM)
ros2 launch nammy_gazebo hotel_nav.launch.py localization:=amcl

# 4. Gazebo World Only + Manual Keyboard Teleop (separate terminal)
ros2 launch nammy_gazebo hotel_world.launch.py
bash scripts/manual_teleop.sh

# 5. Standalone 1:1 Blueprint & Kinematic Inspection in RViz2
ros2 launch nammy_description view_robot.launch.py
```

---

## Repository Layout

```text
Commercial-Hotel-Serving-Robot-v1-Simulation/
├── README.md                              # Complete beginner-to-advanced master guide & math hub
├── LICENSE                                # Proprietary All-Rights-Reserved License
├── NOTICE                                 # Ownership & authorship record
├── SECURITY.md                            # Software security & zero-hardware-config policy
├── requirements.txt                       # Simulation Python dependency list
├── docs/
│   ├── README.md                          # Documentation library index & media legend
│   ├── INSTALLATION.md                    # Fresh Ubuntu 24.04 -> full simulation setup manual
│   ├── ARCHITECTURE.md                    # ROS 2 nodes, Gazebo world, URDF & topic reference
│   ├── MATHEMATICS_AND_PHYSICS.md         # Full kinematics, slosh, EKF, SLAM, AMCL & docking math
│   ├── REAL_VS_SIMULATION.md              # Beginner robotics guide & real-vs-sim digital twin
│   ├── HOTEL_SERVICE_WORKFLOWS.md         # Floor-2 coordinates & 9-stage dining shift workflows
│   └── media/
│       ├── nammy_simulation_demo.mp4      # Clean narrated 720p simulation demonstration video
│       ├── simulation_demo_preview.webp   # Auto-playing animated highlight reel
│       └── sim_01..06_*.png               # Verified simulation stage screenshots
├── maps/
│   ├── README.md                          # Map YAML/PGM math & station coordinate schema
│   ├── grand_celeste_hotel_f2.{pgm,yaml}  # Verified 807.0 m² Floor-2 SLAM occupancy map
│   └── hotel_destinations_gazebo.json     # Dock, Kitchen & Tables 1–6 goal poses
├── scripts/
│   ├── README.md                          # Setup, verification, security & teleop script docs
│   ├── install_ubuntu24_sim.sh            # Automated Ubuntu 24.04 + ROS 2 Jazzy + Gazebo setup
│   ├── download_gazebo_assets.sh          # Gazebo Fuel 3D hotel environment asset pre-loader
│   ├── verify_simulation.sh               # Offline colcon, URDF, plugin & security verifier
│   ├── security_check.py                  # Static secret, path, hardware & copyright auditor
│   └── manual_teleop.sh                   # Keyboard /cmd_vel simulation driving helper
└── src/
    ├── nammy_audio/         (+ README.md) # Simulated sound cues & announcement node
    ├── nammy_bringup/       (+ README.md) # 30 Hz EKF & simulation parameter presets
    ├── nammy_camera/        (+ README.md) # OpenCV HOG/HSV hotel vision & pinhole distance HUD
    ├── nammy_description/   (+ README.md) # 1:1 CAD URDF/Xacro & 22 STL meshes
    ├── nammy_exploration/   (+ README.md) # Yamauchi frontier explorer & SLAM params
    ├── nammy_gazebo/        (+ README.md) # 6-floor hotel SDF world, 9 food/cart models & launches
    ├── nammy_led/           (+ README.md) # Pure-simulation optical state signaling node
    ├── nammy_mapping/       (+ README.md) # Ceres SLAM Toolbox simulation config & saver
    ├── nammy_navigation/    (+ README.md) # Nav2, 12 Hz docking, 50 Hz tray physics & RViz UI
    ├── nammy_sonar/         (+ README.md) # 4-cone ultrasonic fusion PointCloud2 node
    ├── nammy_teleop/        (+ README.md) # Safe keyboard teleoperation with 0.20 s dead-man
    └── nammy_touch_button/  (+ README.md) # Simulated delivery acknowledge HRI node
```

---

<div align="center">

**Commercial Hotel Serving Robot v1 — Simulation Platform**  
Copyright © 2026 **Naman Harshwal**. All Rights Reserved.  
*Software, Autonomy & Simulation Developer: **Naman Harshwal*** · *Hardware, Design Engineer & Owner of Roboroid: **Rajkumar Rao***

</div>

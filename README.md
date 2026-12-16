<!--
  Commercial Hotel Serving Robot v1 — Autonomous Gazebo & ROS 2 Simulation
  Copyright (c) 2026 Naman Harshwal. All Rights Reserved.
  Lead Robotics, Software & Simulation Developer : Naman Harshwal <namanharshwal@gmail.com>
  Hardware, Mechanical Design & Roboroid Owner   : Rajkumar Rao
  License: Proprietary — All Rights Reserved (see LICENSE)
-->

<div align="center">

# Commercial Hotel Serving Robot v1 — Autonomous Gazebo & ROS 2 Simulation

**Enterprise-Grade Digital Twin & Hospitality Robotics Reference Platform**  
*Whole-Room Frontier SLAM · Spill-Safe Dual-Tray Physics · Dynamic Obstacle Rerouting · Sub-2 cm Closed-Loop Auto-Docking*

[![Ubuntu](https://img.shields.io/badge/Ubuntu-24.04_LTS_(Noble)-E95420?logo=ubuntu&logoColor=white)](docs/INSTALLATION.md)
[![ROS 2](https://img.shields.io/badge/ROS_2-Jazzy_Jalisco-22314E?logo=ros&logoColor=white)](docs/INSTALLATION.md)
[![Gazebo](https://img.shields.io/badge/Gazebo-Harmonic_8.15-F58113?logo=gazebo&logoColor=white)](docs/ARCHITECTURE.md)
[![Intel Core i5 Verified](https://img.shields.io/badge/Verified-Intel_Core_i5_Ubuntu_24.04-0071C5?logo=intel&logoColor=white)](scripts/install_ubuntu24_sim.sh)
[![License](https://img.shields.io/badge/License-Proprietary_All_Rights_Reserved-111827)](LICENSE)
[![Security](https://img.shields.io/badge/Security-Simulation_Only_%7C_No_Hardware_Config-059669)](SECURITY.md)

<br/>

[Live Demo](#live-simulation-demonstration) · [Architecture](#system-architecture--operational-flow) · [Beginner Primer](#track-a--beginners-guide-zero-robotics-background) · [Real vs. Simulation](#track-b--physical-robot-vs-simulation-digital-twin) · [Physics & Math](#track-c--physics-kinematics--mathematical-foundations) · [Packages](#modular-workspace--documentation-matrix) · [Quick Start](#ubuntu-2404-deployment--launch-modes)

</div>

---

## Executive Specification Summary

| Platform Parameter | Verified Value / Specification | Scope & Verification Source |
| :--- | :--- | :--- |
| **Target Environment** | Ubuntu **24.04 LTS** · ROS 2 **Jazzy** · Gazebo **Harmonic** (`RTF = 1.0`) | Verified on Intel Core i5 workstation |
| **1:1 Robot Envelope** | $0.806\ \text{m (L)} \times 0.581\ \text{m (W)} \times 1.626\ \text{m (H)}$ | [`nammy_robot.urdf.xacro`](src/nammy_description/urdf/nammy_robot.urdf.xacro) |
| **Mass & Center of Mass** | $m = 57.93\ \text{kg}$ · $\text{CoM} = (-0.0097,\ -0.000013,\ 0.7665)\ \text{m}$ | [`nammy_robot/model.sdf`](src/nammy_gazebo/models/nammy_robot/model.sdf) |
| **Differential Drivetrain** | Track $L = 0.380\ \text{m}$ ($b = 0.190\ \text{m}$) · Wheel Radius $R = 0.050\ \text{m}$ | Closed-loop velocity control on `/cmd_vel` |
| **Autonomy Stack** | **EKF (`30 Hz`)** · **Ceres SLAM** · **AMCL + A\* + DWB (`15 Hz`)** · **Aligner (`12 Hz`)** | [`nammy_bringup`](src/nammy_bringup/README.md), [`nammy_navigation`](src/nammy_navigation/README.md) |
| **SLAM Coverage Performance** | **44 / 44** frontiers · **807.0 m²** mapped · **0 recoveries** · **2.6 cm** return | [`nammy_exploration`](src/nammy_exploration/README.md) |
| **Table & Dock Precision** | Tables **4.3 – 7.9 cm** (`1.1° – 2.2°`) · Dock Lock **1.8 cm / 2.0°** | `hotel_docking_server.py` |
| **Simulated Power Pack** | Virtual `24V 30.0 Ah` LiFePO₄ (`27.65 V`, `+4.20 A` smart dock charging) | `sim_ultrasonic_battery_node.py` |

> [!IMPORTANT]
> **Ownership, Licensing & Zero-Hardware Security Policy:**
> - **Software, Autonomy, Navigation & Simulation Developer:** **Naman Harshwal** (`namanharshwal@gmail.com`) — *Lead & sole software developer of every ROS 2 node, simulation plugin, Gazebo world/food asset, navigation stack, vision/sonar simulator, RViz2 C++ UI panel, and documentation in this repository.*
> - **Hardware, Mechanical Design Engineer & Owner of Roboroid Company & Robot Platform:** **Rajkumar Rao**
> - Distributed strictly under a **Proprietary Software License — All Rights Reserved** ([`LICENSE`](LICENSE), [`NOTICE`](NOTICE)). Strictly **simulation-only**: zero physical hardware configurations, microcontroller firmware, wiring pinouts, motor driver configs, or secret credentials exist anywhere in this repository ([`SECURITY.md`](SECURITY.md)).

---

## Live Simulation Demonstration

> **Full-Shift Autonomous Highlight Reel:** Autonomous SLAM Exploration $\to$ Chef's Kitchen Pass Dual-Tray Load $\to$ Corridor Luggage Cart Yield & Reroute $\to$ Tables 1–6 Plated Service $\to$ Custom-Pin Dish Bussing $\to$ `1.8 cm` Home Charging Lock.

<div align="center">
  <img src="docs/media/simulation_demo_preview.webp" alt="Commercial Hotel Serving Robot v1 Autonomous Simulation Highlight Demo" width="100%" />
</div>

- **Full 720p Narrated Simulation Demonstration (`02:21`, `16.6 MB`, H.264 + AAC, Ad-Free):**
  - Repository Copy: [`docs/media/nammy_simulation_demo.mp4`](docs/media/nammy_simulation_demo.mp4)
  - Direct Raw Stream / Download: [`nammy_simulation_demo.mp4` (GitHub Raw)](https://github.com/namanharshwal/Commercial-Hotel-Serving-Robot-v1-Simulation/raw/main/docs/media/nammy_simulation_demo.mp4)

### Visual Stage-by-Stage Walkthrough

| Phase | Simulated Operation & Verified Quantitative Telemetry | Capture |
| :--- | :--- | :---: |
| **1. Autonomous Room SLAM** | Explores **44 / 44** reachable frontiers across **807.0 m²** Floor-2 suite with **0 recoveries**; returns to dock at **2.6 cm / 2.0°** | ![Autonomous SLAM](docs/media/sim_01_slam.png) |
| **2. Chef Kitchen Load** | Aligns within **7.9 cm** at Kitchen Pass; loads Course Batch 1 (`T1 Steak`, `T4 VIP Cloche`, `T2 Cappuccino`, `T3 Brunch`) across both trays | ![Kitchen Dual Tray Load](docs/media/sim_02_kitchen_load.png) |
| **3. Dynamic Cart Yield** | Detects corridor luggage cart ahead via simulated LiDAR + ultrasonic cones (`EMERGENCY_STOP` yield $\to$ Nav2 costmap detour) | ![Luggage Cart Yield](docs/media/sim_03_luggage_avoidance.png) |
| **4. Table Service (T1–T6)** | Closed-loop alignment (**4.3 – 7.9 cm**) placing plated meals directly onto guest dining tables with audio chimes & LEDs | ![VIP Delivery](docs/media/sim_04_vip_delivery.png) |
| **5. Custom-Pin Bussing** | Dispatched via `/nammy/goal_pose` (**5.9 cm**) to pick up `bussing_cleared_stack` and offload onto Kitchen Sanitizing Mat (**5.3 cm**) | ![Dish Bussing](docs/media/sim_05_dish_bussing.png) |
| **6. Sub-2 cm Dock Lock** | Final `12 Hz` lock onto Home Charger at **1.8 cm / 2.0°** (`Part-2: 2.6 cm / 1.9°`), engaging simulated smart charge (`27.65V / +4.20A`) | ![Docked Charging](docs/media/sim_06_dock_charging.png) |

---

## System Architecture & Operational Flow

### Control & Sensor Fusion Pipeline

```mermaid
flowchart LR
    subgraph GZ["Gazebo Harmonic World (200 Hz Physics)"]
        DIFF["DiffDrive & Passive Casters"]
        SENS["360° LiDAR + 9-Axis IMU + Chest RGB Camera"]
    end

    BRIDGE["ros_gz_bridge + Sim Clock"]
    EKF["30 Hz EKF Sensor Fusion (odom + imu)"]
    SLAM_AMCL["Ceres SLAM / AMCL Particle Localization"]
    SONAR["20 Hz 4-Cone Ultrasonic Shield (PointCloud2)"]
    VISION["13 Hz OpenCV HOG/HSV Vision AI"]
    NAV2["Nav2 Global A* + 15 Hz DWB Trajectory Scorer"]
    DIRECTOR["Food Service Director (50 Hz Tray Pose) & 12 Hz Aligner"]
    HRI[" Hospitality LEDs + Chimes + Touch HRI + Virtual 24V BMS"]

    SENS --> BRIDGE
    BRIDGE -->|"/odom, /imu/data"| EKF
    EKF -->|"/odometry/filtered + TF"| SLAM_AMCL
    BRIDGE -->|"/scan"| SLAM_AMCL
    BRIDGE -->|"/scan"| SONAR
    BRIDGE -->|"/camera/image_raw"| VISION
    SLAM_AMCL --> NAV2
    SONAR -->|"/sonar/obstacle_cloud + Safety Stop"| NAV2
    VISION -->|"/vision/hotel_summary + Alert"| DIRECTOR
    DIRECTOR -->|"Goal Poses"| NAV2
    NAV2 -->|"/cmd_vel"| BRIDGE
    DIRECTOR -->|"Direct Final Align /cmd_vel"| BRIDGE
    DIRECTOR -->|"50 Hz set_pose_vector"| GZ
    DIRECTOR --> HRI
    BRIDGE -->|"Wheel Setpoints"| DIFF
```

### Hospitality Shift State Lifecycle

```mermaid
flowchart TD
    DOCK0["HOME CHARGING DOCK (0.00, 0.00)"] --> CHOICE{"Mission Launch Mode"}
    CHOICE -->|"Phase A: hotel_explore"| EXP["Yamauchi Frontier SLAM (44/44 Frontiers, 807.0 m²)"]
    EXP --> SAVE["Save Map + Return to Dock (2.6 cm / 2.0°)"]
    CHOICE -->|"Phase B: hotel_food_service_showcase"| K1["KITCHEN #1 (7.9 cm): Load Batch 1 (T1, T4, T2, T3)"]
    K1 --> T1["Serve TABLE_1 (4.3 cm): Steak Feast"]
    T1 --> CART["Luggage Cart Yield -> Nav2 Costmap Detour -> Serve TABLE_2"]
    CART --> T43["Serve TABLE_4 VIP Cloche (5.0 cm) & TABLE_3 Brunch (4.9 cm)"]
    T43 --> K2["KITCHEN #2 Reload (5.4 cm): Load T5 & T6"]
    K2 --> T56["Serve TABLE_5 Salon (7.0 cm) & TABLE_6 Window (7.9 cm)"]
    T56 --> BUSS["CUSTOM_PIN Pickup (5.9 cm) -> KITCHEN Sanitizing Mat (5.3 cm)"]
    BUSS --> DOCK1["12 Hz Dock Lock (1.8 cm / 2.0°) -> CHARGING (27.65V / +4.20A)"]
```

---

## Track A — Beginner's Guide (Zero Robotics Background)

> New to ROS 2, Gazebo, or autonomous robots? Start with the four core concepts below—no hardware or programming prerequisite required. For a complete operational shift walkthrough, see [**`docs/HOTEL_SERVICE_WORKFLOWS.md`**](docs/HOTEL_SERVICE_WORKFLOWS.md).

### The Four Building Blocks Explained Simply

| Component | Real-World Hotel Analogy | Engineering Responsibility |
| :--- | :--- | :--- |
| **1. Robot Blueprint (`URDF`)** | Architectural tape measure & CAD suit | Defines exact width (`0.581 m`), height (`1.626 m`), weight (`57.93 kg`), wheel radius (`0.050 m`), tray deck elevations, and exact sensor bolt positions |
| **2. Gazebo Harmonic (3D Simulator)** | Virtual luxury hotel + laws of physics | Simulates gravity ($9.80\ \text{m/s}^2$), marble floor friction, perimeter glass walls, diners, lighting, plated meals, and virtual sensor beams at `200 Hz` |
| **3. ROS 2 Jazzy (Middleware Spine)** | Hotel radio dispatch & kitchen ticket network | Connects independent specialist programs (**Nodes**) over named streams (**Topics** like `/scan`), trackable tasks (**Actions**), and spatial rulers (**TF Tree**) |
| **4. RViz2 (Operator Control Wall)** | The robot's live "X-Ray Brain View" | Visualizes the 2D occupancy blueprint, red safety costmaps around chairs, live laser rays, planned green paths, segmented camera HUD, and docking controls |

<details>
<summary><strong>Expand Plain-English Explanation: How Nammy Navigates a Crowded Dining Floor Without Spilling</strong></summary>

1. **Building Memory (Mapping / SLAM):** On its first visit, Nammy sweeps a virtual floor-level laser beam (`0.12–12.0 m`) to paint white pixels for open walkways and black pixels for solid tables/walls—remembering previously visited corners (**loop closure**) so hallways align cleanly without double walls.
2. **Knowing Its Location (EKF + AMCL):** Nammy counts how far each drive wheel turns, checks its internal gyro compass `30 times per second` (**EKF**), and matches live laser hits against the saved map using up to `1,500` probability guesses (**AMCL**).
3. **Drawing Safe Paths Around Obstacles (Costmap + A\* + DWB):** Every obstacle receives an invisible safety cushion (`0.65 m` inflation halo). A global planner (**A\***) plots the centerline route through dining aisles while a local planner (**DWB**) simulates `800` short trajectories `15 times per second`—picking only smooth, spill-safe motions.
4. **Precision Serving & Polite Interaction:** Inside the final centimeter zone, a dedicated `12 Hz` closed-loop aligner eases Nammy within `1.8 – 7.9 cm` of tables or chargers, flashes intuitive perimeter LEDs, plays polite arrival chimes, and awaits guest confirmation before departing.

</details>

---

## Track B — Physical Robot vs. Simulation Digital Twin

The simulation runs the **exact same autonomy, estimation, planning, perception, and docking software algorithms** used on physical hospitality platforms—only the bottom hardware I/O layer is swapped cleanly for Gazebo physics and virtual sensor bridges ([**`docs/REAL_VS_SIMULATION.md`**](docs/REAL_VS_SIMULATION.md)).

| Subsystem | Conceptual Operation on Real Physical Robot | Equivalent Digital Twin in Simulation | Package Reference |
| :--- | :--- | :--- | :--- |
| **Drivetrain & Chassis** | Twin DC traction motors w/ quadrature encoders + 4 corner swivel casters (`57.93 kg` chassis) | Gazebo `DiffDrive` physics plugin (`R = 0.050 m`, `L = 0.380 m`) + passive corner casters | [`nammy_description`](src/nammy_description/README.md) · [`nammy_gazebo`](src/nammy_gazebo/README.md) |
| **Compute & Sync** | Onboard Linux workstation running ROS 2 autonomy nodes | Ubuntu 24.04 desktop (`use_sim_time:=true`) synced to Gazebo `/clock` | Workspace root |
| **360° LiDAR Scanner** | Rotating optical laser scanner measuring dining room floor geometry | Gazebo GPU raycast 2D `LaserScan` (`0.12–12.0 m`, `z = 0.168 m`) on `/scan` | [`nammy_mapping`](src/nammy_mapping/README.md) |
| **9-Axis MEMS IMU** | Solid-state gyro + accelerometer measuring turn rates & chassis orientation | Gazebo `Imu` sensor plugin streaming `/imu/data` fused in `30 Hz` EKF | [`nammy_bringup`](src/nammy_bringup/README.md) |
| **4-Channel Ultrasonic** | Bumper acoustic rangefinders catching transparent glass walls & low curbs | `sim_ultrasonic_battery_node.py` + `sonar_fusion_node.py` (`15°` cones, `< 0.15 m` stop) | [`nammy_sonar`](src/nammy_sonar/README.md) |
| **Chest Vision Camera** | Forward wide-angle RGB camera observing standing/seated hotel guests | Gazebo OGRE2 pinhole RGB camera + OpenCV HOG/HSV `sim_hotel_vision_node` | [`nammy_camera`](src/nammy_camera/README.md) |
| **Dual Serving Trays** | Upper & lower laminated service shelves (`z = 1.062 m` / `0.781 m`) | `50 Hz` quaternion rigid-body tray sync via `set_pose_vector` | [`nammy_navigation`](src/nammy_navigation/README.md) |
| **Hospitality HRI** | Capacitive delivery touch button, perimeter RGB LEDs & lobby speakers | `touch_button_node`, `led_controller_node`, `audio_player_node` (`paplay`/`aplay`) | [`nammy_touch_button`](src/nammy_touch_button/README.md) · [`nammy_led`](src/nammy_led/README.md) · [`nammy_audio`](src/nammy_audio/README.md) |
| **Smart Battery & Dock** | `24V` LiFePO₄ pack + BMS telemetry + floor charging contacts | `/battery_state` model: drive draw proportional to speed, `+4.20 A` smart charge when `DOCKED` | [`nammy_navigation`](src/nammy_navigation/README.md) |

---

## Track C — Physics, Kinematics & Mathematical Foundations

> All parameters below reflect exact verified calibration constants inside this repository. Full step-by-step derivations, Jacobian structures, and worked examples live in [**`docs/MATHEMATICS_AND_PHYSICS.md`**](docs/MATHEMATICS_AND_PHYSICS.md).

### Core Mathematical Models Overview

| Layer | Formulation / Governing Relation | Key Tuned Parameters | Source Module |
| :--- | :--- | :--- | :--- |
| **Liquid Slosh Stability** | $\theta_{\text{slosh}} = \arctan\!\left(\frac{\|a_{\text{horiz}}\|}{g}\right)$ | $a_{x,\max} = 0.40$, $a_{\text{decel}} = -0.45\ \text{m/s}^2 \Rightarrow \theta_{\text{slosh}} \le 2.63^\circ$ | `nav2_sim_params.yaml` |
| **Diff-Drive Kinematics** | $v_x = \frac{R}{2}(\dot{\phi}_R+\dot{\phi}_L),\quad \omega_z = \frac{R}{L}(\dot{\phi}_R-\dot{\phi}_L),\quad R_{\text{ICC}} = \frac{v_x}{\omega_z}$ | $R = 0.050\ \text{m}$, $L = 0.380\ \text{m}$, $b = L/2 = 0.190\ \text{m}$ | `nammy_robot.urdf.xacro`, `teleop_keyboard.py` |
| **50 Hz Tray SE(3) Sync** | $\mathbf{p}_{\text{dish}} = \mathbf{p}_r + R(\mathbf{q}_r)\mathbf{p}_{\text{off}},\quad \mathbf{q}_{\text{dish}} = \mathbf{q}_r \otimes \mathbf{q}_{\text{off}}$ | $\mathbf{p}_{\text{off}} = [0.3215, 0, z_{\text{low/up}}]^T$, $z = 0.7812 / 1.0620\ \text{m}$ | `hotel_food_service_director.py` |
| **30 Hz Sensor EKF** | $\hat{\mathbf{x}}_{k\|k} = \hat{\mathbf{x}}_{k\|k-1} + K_k(\mathbf{z}_k - H\hat{\mathbf{x}}_{k\|k-1})$ | `odom0` $(v_x, v_y, \omega_z)$ var $(0.05, 0.005, 0.20)$; `imu0` var $0.01$ | `ekf.yaml` |
| **Bayes Log-Odds & Ceres SLAM** | $l_t(m_i) = l_{t-1}(m_i) + \ln\frac{p(m_i\|z_t)}{1-p(m_i\|z_t)}$ | $0.05\ \text{m}$ resolution, $6.0\ \text{m}$ loop closure, $70$-scan buffer | `slam_toolbox_sim_params.yaml` |
| **Yamauchi Frontier Score** | $\text{Score}(c) = \frac{\text{size}(c) \cdot 2.5}{(1.0 + 1.2d)\,(1.0 + 3.0(\Delta\theta/\pi)^2)}$ | Cluster split $> 45$ cells into $4\dots12$ sectors; `min_size = 3` | `frontier_explorer.py` |
| **Costmap Decay & DWB (`15 Hz`)** | $\text{cost}(d) = \exp(-5.0\,(d - 0.42))\cdot 252$ | $800$ trajectories (`20 vx × 40 vtheta`) over $1.7\ \text{s}$ | `nav2_sim_params.yaml` |
| **Closed-Loop Aligner (`12 Hz`)** | Hysteresis `tol + 0.035 m` + anti-stiction `2-on/1-off` pulses | $\omega_{\text{pulse}} = \pm 0.28\ \text{rad/s}$, yaw tol $0.044\ \text{rad}\ (2.5^\circ)$ | `hotel_docking_server.py` |
| **Sonar Cones & Vision** | $\mathbf{p}_i = \mathbf{s} + r[\cos\theta_i,\sin\theta_i,0]^T,\quad Z \approx K / h_{\text{px}}$ | $4\times 15^\circ$ cones (`< 0.15 m` stop); $K_{\text{guest}} = 210.0$ (`< 1.15 m` alert) | `sonar_fusion_node.py`, `sim_hotel_vision_node.py` |
| **Virtual 24V Battery BMS** | $I = -(1.4 + 4.8\|v\| + 2.2\|\omega\|)\ \text{A}$ ($\text{Charge}: +4.20\ \text{A}$) | `30.0 Ah` LiFePO₄ pack, `27.65 V` at full docked charge | `sim_ultrasonic_battery_node.py` |

<details>
<summary><strong>Expand Detailed Mathematical Equations (Kinematics, Stability, Quaternions, EKF, SLAM, Nav2 & Control)</strong></summary>

#### 1. Differential-Drive Inverse Kinematics & Pose Integration
Given target chassis twist $(v_x, \omega_z)$ on `/cmd_vel`, each wheel angular spin $\dot{\phi}_L, \dot{\phi}_R$ and planar Runge-Kutta step over $\Delta t$ is:

$$v_L = v_x - \frac{L}{2}\omega_z, \qquad v_R = v_x + \frac{L}{2}\omega_z, \qquad \dot{\phi}_L = \frac{v_L}{R}, \qquad \dot{\phi}_R = \frac{v_R}{R}$$

$$\psi_{k+1} = \operatorname{wrap}_{\pi}(\psi_k + \omega_z \Delta t), \qquad x_{k+1} = x_k + v_x \cos\!\left(\psi_k + \frac{1}{2}\omega_z\Delta t\right)\Delta t, \qquad y_{k+1} = y_k + v_x \sin\!\left(\psi_k + \frac{1}{2}\omega_z\Delta t\right)\Delta t$$

#### 2. Dynamic Tipping Safety & Liquid Slosh Margin
At total mass $m = 57.93\ \text{kg}$ ($W = 567.7\ \text{N}$) and $\text{CoM}$ height $z_{\text{com}} = 0.7665\ \text{m}$ over lateral half-track $b = 0.190\ \text{m}$:

$$a_{\text{tip, lat}} = g \cdot \frac{b}{z_{\text{com}}} \approx 9.80 \cdot \frac{0.190}{0.7665} \approx 2.43\ \text{m/s}^2 \qquad \text{vs. peak DWB } a_c = v_{\max}\omega_{\max} \le 0.306\ \text{m/s}^2\ (\text{> 7.9× safety margin})$$

#### 3. AMCL Likelihood Field & DWB Multi-Critic Trajectory Utility
For $N \in [300, 1500]$ particles and $M = 180$ laser beams, measurement likelihood blends Gaussian obstacle proximity with uniform outlier weighting:

$$p(z_t \mid x_t, m) = z_{\text{hit}}\,\mathcal{N}(d_{\text{hit}}; 0, \sigma_{\text{hit}}^2) + \frac{z_{\text{rand}}}{z_{\max}} \qquad (z_{\text{hit}} = 0.85,\ z_{\text{rand}} = 0.10,\ \sigma_{\text{hit}} = 0.15\ \text{m})$$

At `15.0 Hz`, `DWB` scores `800` candidate trajectories via the linear weighted sum:

$$J(v, \omega) = 32.0\,\text{PathDist} + 24.0\,\text{PathAlign} + 24.0\,\text{GoalDist} + 18.0\,\text{RotateToGoal} + 16.0\,\text{GoalAlign} + 0.08\,\text{BaseObstacle}$$

</details>

---

## Floor-2 Hospitality Suite & Verified Telemetry

### Floor-2 Registered Service Coordinates (`maps/hotel_destinations_gazebo.json`)

| Station Key | Map Pose `(X, Y, Yaw)` | Hospitality Assignment |
| :--- | :---: | :--- |
| `dock` | `(0.00, 0.00, 0.000 rad)` | Home Charging Pad (Origin Reference) |
| `kitchen` | `(0.85, -1.32, -1.571 rad)` | Chef's Kitchen Pass (`f2_kitchen_prep_counter`) & Dish Sanitizing Mat |
| `table_1` | `(2.80, +1.85, +1.571 rad)` | North-East Banquet Suite — `order_t1_steak_feast` |
| `table_2` | `(1.55, -3.20, 0.000 rad)` | North-West Bistro — `order_t2_coffee_pastry` |
| `table_3` | `(7.00, -5.15, -1.571 rad)` | Garden Alcove — `order_t3_bagel_brunch` |
| `table_4` | `(4.85, 0.00, 0.000 rad)` | Executive VIP Marble Round — `order_t4_vip_cloche` |
| `table_5` | `(11.50, +1.70, +1.571 rad)` | South Banquet Salon — `order_t5_salad_carafe` |
| `table_6` | `(10.25, -3.20, 0.000 rad)` | South Bistro Window — `order_t6_cake_refreshment` |

### End-to-End Quantitative Telemetry Benchmarks

| Shift Stage | Target | Verified Log Accuracy (Position / Yaw) | Operational Highlights |
| :--- | :--- | :--- | :--- |
| **Phase 1: Frontier SLAM** | Floor-2 Suite $\to$ `DOCK` | **2.6 cm · 2.0°** | `44 / 44` reachable frontiers, `0` recoveries, `807.0 m²` mapped |
| **Kitchen Batch 1** | `KITCHEN` | **7.9 cm · 2.2°** | Loads `T1`, `T4`, `T2`, `T3` across Upper (`1.062 m`) & Lower (`0.781 m`) Trays |
| **Table 1 Serve** | `TABLE_1` | **4.3 cm · 1.9°** | Plated steak order transferred smoothly onto Table 1 |
| **Luggage Cart Yield** | Corridor (`T1 → T2`) | Dynamic `EMERGENCY_STOP` $\to$ Detour | Live LiDAR + sonar reflex halt followed by Nav2 reroute to Table 2 |
| **VIP Table 4 & Table 3** | `TABLE_4` / `TABLE_3` | **5.0 cm · 1.7°** / **4.9 cm · 1.6°** | Cloche VIP dish & Garden Alcove brunch served |
| **Kitchen Reload + Wing 2** | `KITCHEN` $\to$ `T5`, `T6` | **5.4 cm** $\to$ **7.0 cm**, **7.9 cm** | South Banquet & Bistro Window completed |
| **Custom-Pin Bussing** | `CUSTOM_PIN` $\to$ `KITCHEN` | **5.9 cm · 1.8°** $\to$ **5.3 cm · 1.1°** | Dispatched via `/nammy/goal_pose`, loads `bussing_cleared_stack` $\to$ Sanitizing Mat |
| **Home Charging Dock** | `DOCK` | **1.8 cm · 2.0°** (`Part-2: 2.6 cm / 1.9°`) | `/battery_state`: `27.65 V`, `+4.20 A CHARGING` (`100% / 30.0 Ah`) |

---

## Modular Workspace & Documentation Matrix

Every top-level folder and all **12 ROS 2 packages** ship with a dedicated, structured **`README.md`** covering plain-English hospitality purpose, architecture, math, ROS interfaces, and launch commands.

### Engineering Manuals & Top-Level Directories

| Module / Folder | Dedicated Guide | Scope & Audience |
| :--- | :--- | :--- |
| **Mathematics & Physics** | [`docs/MATHEMATICS_AND_PHYSICS.md`](docs/MATHEMATICS_AND_PHYSICS.md) | Complete derivations: kinematics, slosh limits, `SE(3)` quaternions, EKF, Ceres SLAM, AMCL, DWB & docking |
| **Real vs. Simulation Twin** | [`docs/REAL_VS_SIMULATION.md`](docs/REAL_VS_SIMULATION.md) | Beginner robotics primer & 12-subsystem conceptual parity table (zero hardware secrets) |
| **Hotel Workflows** | [`docs/HOTEL_SERVICE_WORKFLOWS.md`](docs/HOTEL_SERVICE_WORKFLOWS.md) | Floor-2 coordinates, Phase A exploration, and 9-stage Phase B delivery & bussing sequence |
| **System Architecture** | [`docs/ARCHITECTURE.md`](docs/ARCHITECTURE.md) | Package build types, Gazebo plugin configuration, topic topology & sensor parameters |
| **Installation Manual** | [`docs/INSTALLATION.md`](docs/INSTALLATION.md) | Clean Ubuntu 24.04 LTS OS setup through Gazebo verification on Intel Core i5 & compatible hosts |
| **Folder Guides** | [`docs/README.md`](docs/README.md) · [`maps/README.md`](maps/README.md) · [`scripts/README.md`](scripts/README.md) | Media index, `675 × 517` PGM pixel-to-world math, installer/verifier & security audit guides |

### ROS 2 Packages (`src/*`)

| Layer | Package | Build Type | Primary Hotel Service Function | Documentation |
| :--- | :--- | :---: | :--- | :--- |
| **Simulation & Model** | `nammy_description` | `ament_cmake` | 1:1 CAD URDF/Xacro, `22` STL meshes, REP-103 transforms, standalone RViz kinematics | [`README.md`](src/nammy_description/README.md) |
| **Simulation & World** | `nammy_gazebo` | `ament_cmake` | 6-Floor Grand Celeste SDF (`200 Hz`), `ros_gz_bridge`, 9 gourmet/cart models & launches | [`README.md`](src/nammy_gazebo/README.md) |
| **Estimation & Config** | `nammy_bringup` | `ament_cmake` | `30 Hz` EKF sensor fusion (`ekf.yaml`: `/odom` + `/imu/data`) & waypoint patrols | [`README.md`](src/nammy_bringup/README.md) |
| **SLAM & Mapping** | `nammy_mapping` | `ament_cmake` | Online async `slam_toolbox` Ceres pose-graph solver (`0.05 m`) & `save_map.py` | [`README.md`](src/nammy_mapping/README.md) |
| **Autonomous Discovery** | `nammy_exploration` | `ament_cmake` | Yamauchi frontier clustering, sector arc splitting, utility scoring & dock return | [`README.md`](src/nammy_exploration/README.md) |
| **Core Autonomy & UI** | `nammy_navigation` | `ament_cmake` | AMCL, Costmaps, A\*, `15 Hz` DWB, `12 Hz` aligner, `50 Hz` tray sync, BMS & C++ RViz panels | [`README.md`](src/nammy_navigation/README.md) |
| **Vision Perception** | `nammy_camera` | `ament_python` | OpenCV HOG + HSV segmentation (`IoU ≤ 0.35` NMS) & pinhole distance HUD | [`README.md`](src/nammy_camera/README.md) |
| **Safety Shield** | `nammy_sonar` | `ament_python` | 4-channel `15°` ultrasonic arc projection to `PointCloud2` & `< 0.15 m` reflex stop | [`README.md`](src/nammy_sonar/README.md) |
| **Optical HRI** | `nammy_led` | `ament_python` | Pure-simulation RGB state machine across `TRANSIT`, `DELIVERY_COMPLETE`, `CHARGING`, `ESTOP` | [`README.md`](src/nammy_led/README.md) |
| **Tactile HRI** | `nammy_touch_button` | `ament_python` | Tap vs. `≥ 1.5 s` long-press guest delivery confirmation & feedback dispatch | [`README.md`](src/nammy_touch_button/README.md) |
| **Acoustic HRI** | `nammy_audio` | `ament_python` | Non-blocking `8`-cue `.wav` hospitality chime engine & concierge TTS announcer | [`README.md`](src/nammy_audio/README.md) |
| **Manual Teleop** | `nammy_teleop` | `ament_python` | `WASD`/Arrow keyboard control, 5 speed gears ($\omega = v / 0.190$), `0.20 s` dead-man switch | [`README.md`](src/nammy_teleop/README.md) |

---

## Ubuntu 24.04 Deployment & Launch Modes

### 1. Automated Installation & Verification

> Detailed step-by-step OS-to-simulation instructions (including Mesa graphics configuration & Fuel model caching) live in [**`docs/INSTALLATION.md`**](docs/INSTALLATION.md).

```bash
# 1. Clone repository & install ROS 2 Jazzy + Gazebo Harmonic + workspace dependencies
sudo apt update && sudo apt install -y git curl
git clone https://github.com/namanharshwal/Commercial-Hotel-Serving-Robot-v1-Simulation.git
cd Commercial-Hotel-Serving-Robot-v1-Simulation
bash scripts/install_ubuntu24_sim.sh
source ~/.bashrc

# 2. Run clean static security audit, URDF expansion & plugin checks
bash scripts/verify_simulation.sh
```

### 2. Simulation Launch Modes

| Mode | Command | Intended Outcome |
| :--- | :--- | :--- |
| **Full Food Service Showcase** | `ros2 launch nammy_navigation hotel_food_service_showcase.launch.py` | End-to-end shift: kitchen load, dynamic cart detour, Tables 1–6, bussing & `1.8 cm` dock |
| **Autonomous Frontier SLAM** | `ros2 launch nammy_gazebo hotel_explore.launch.py` | Discovers unknown Floor-2 areas cleanly (`44/44`), saves map & auto-docks |
| **Interactive Nav2 + RViz UI** | `ros2 launch nammy_gazebo hotel_nav.launch.py localization:=amcl` | Operator dispatch via custom `Docking station` & `Camera` RViz2 panels |
| **Manual Driving Showcase** | `ros2 launch nammy_gazebo hotel_world.launch.py` + `./scripts/manual_teleop.sh` | Clean Gazebo world alongside dead-man-protected manual teleoperation |
| **1:1 URDF Blueprint Inspect** | `ros2 launch nammy_description view_robot.launch.py` | Lightweight standalone 1:1 CAD inspection with optional joint sliders |

---

## Repository Layout

```text
Commercial-Hotel-Serving-Robot-v1-Simulation/
├── README.md                              # Executive master engineering reference & showcase hub
├── LICENSE                                # Proprietary All-Rights-Reserved License
├── NOTICE                                 # Formal authorship & platform ownership record
├── SECURITY.md                            # Zero-hardware-configuration & hygiene enforcement policy
├── requirements.txt                       # Simulation Python package requirements
├── docs/
│   ├── README.md                          # Documentation index & media legend
│   ├── INSTALLATION.md                    # Fresh Ubuntu 24.04 -> ROS 2 Jazzy + Gazebo Harmonic manual
│   ├── ARCHITECTURE.md                    # Modular ROS 2 stack, sensor plugins & SDF world details
│   ├── MATHEMATICS_AND_PHYSICS.md         # Full derivations for motion, EKF, SLAM, Nav2 & docking
│   ├── REAL_VS_SIMULATION.md              # Non-technical primer & 12-subsystem digital twin parity
│   ├── HOTEL_SERVICE_WORKFLOWS.md         # Station map & 9-stage dining, detour & bussing shift
│   └── media/
│       ├── nammy_simulation_demo.mp4      # Clean narrated 720p simulation video
│       ├── simulation_demo_preview.webp   # Auto-playing animated shift preview
│       └── sim_01..06_*.png               # Verified stage telemetry captures
├── maps/
│   ├── README.md                          # OccupancyGrid PGM pixel-to-world math & station JSON
│   ├── grand_celeste_hotel_f2.{pgm,yaml}  # Verified 807.0 m² Floor-2 SLAM occupancy grid
│   └── hotel_destinations_gazebo.json     # Dock, Kitchen & Tables 1–6 registered poses
├── scripts/
│   ├── README.md                          # Installer, pre-loader, verifier, auditor & teleop docs
│   ├── install_ubuntu24_sim.sh            # Automated Ubuntu 24.04 setup & workspace compiler
│   ├── download_gazebo_assets.sh          # Offline Fuel 3D hotel environment asset cache script
│   ├── verify_simulation.sh               # Offline colcon build, URDF, launch & plugin verifier
│   ├── security_check.py                  # Static hardware-exclusion, secret & copyright auditor
│   └── manual_teleop.sh                   # Keyboard /cmd_vel manual control wrapper
└── src/
    ├── nammy_audio/         (+ README.md) # Non-blocking .wav chimes & announcement engine
    ├── nammy_bringup/       (+ README.md) # 30 Hz EKF sensor fusion & baseline parameters
    ├── nammy_camera/        (+ README.md) # OpenCV HOG/HSV vision & pinhole distance HUD
    ├── nammy_description/   (+ README.md) # 1:1 CAD URDF/Xacro, 22 STL meshes & RViz simulator
    ├── nammy_exploration/   (+ README.md) # Yamauchi frontier clustering, scoring & auto-return
    ├── nammy_gazebo/        (+ README.md) # 6-floor hotel SDF world, 9 food/cart models & launches
    ├── nammy_led/           (+ README.md) # Pure-simulation optical hospitality state machine
    ├── nammy_mapping/       (+ README.md) # Online async Ceres SLAM Toolbox config & saver
    ├── nammy_navigation/    (+ README.md) # AMCL, DWB, 12 Hz aligner, 50 Hz tray sync & C++ UI
    ├── nammy_sonar/         (+ README.md) # 4-cone ultrasonic PointCloud2 & < 0.15 m safety stop
    ├── nammy_teleop/        (+ README.md) # 5-gear spill-safe teleop with 0.20 s dead-man switch
    └── nammy_touch_button/  (+ README.md) # Tap / hold delivery acknowledgment state machine
```

---

<div align="center">

**Commercial Hotel Serving Robot v1 — Autonomous Simulation Platform**  
Copyright © 2026 **Naman Harshwal**. All Rights Reserved.  
*Software, Autonomy & Simulation Developer: **Naman Harshwal*** · *Hardware, Design Engineer & Owner of Roboroid: **Rajkumar Rao***

</div>

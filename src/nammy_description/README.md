<!--
  Commercial Hotel Serving Robot v1 — Autonomous Gazebo & ROS 2 Simulation
  Copyright (c) 2026 Naman Harshwal. All Rights Reserved.
  Lead Robotics, Software & Simulation Developer : Naman Harshwal <namanharshwal@gmail.com>
  Hardware, Mechanical Design & Roboroid Owner   : Rajkumar Rao
  License: Proprietary — All Rights Reserved (see LICENSE)
-->

<div align="center">

[← Root README](../../README.md) · [Math & Physics](../../docs/MATHEMATICS_AND_PHYSICS.md) · [Architecture](../../docs/ARCHITECTURE.md) · [Real vs. Simulation](../../docs/REAL_VS_SIMULATION.md)

</div>

---

# `nammy_description` — 1:1 Digital Robot Blueprint & Kinematic Model

| Package Metadata | Specification |
| :--- | :--- |
| **ROS 2 Package** | `nammy_description` |
| **Build Type** | `ament_cmake` |
| **Subsystem Layer** | Core Simulation — Rigid-Body URDF/Xacro & TF Geometry |
| **Primary Assets** | `urdf/nammy_robot.urdf.xacro` · `22` Production `.STL` Meshes (`red_torso_link.STL` & `base_link.STL` rear-embossed **`ETHICAL ROBOTICS` / `-NAMAN HARSHWAL`**) · `3` RViz Profiles |
| **Primary Launch** | `ros2 launch nammy_description view_robot.launch.py` |

---

## 1. Plain-English Overview & Hospitality Role

Before autonomous planning or 3D visualization can operate, software requires a mathematically exact digital tape measure of the robot's physical hull. **`nammy_description`** supplies that 1:1 blueprint across RViz2, Gazebo, and Nav2:
- **Precision Table Clearance (`0.581 m` width, `0.42 m` planning footprint):** Prevents tray overhangs and wheel skirts from brushing dining tables or guest chairs.
- **Calibrated Sensor Elevations:** Places the virtual 360° LiDAR low enough (`z = 0.168 m`) to detect low chair legs and luggage carts while mounting the chest RGB camera near table-service eye level (`z = 1.312 m`).
- **Dual Serving Tray Geometry:** Anchors Lower (`z = 0.775 m` structural shelf) and Upper (`z = 1.056 m`) trays cleanly over the chassis support envelope.

---

## 2. Package Architecture & Transform Flow

```mermaid
flowchart LR
    XACRO["nammy_robot.urdf.xacro + 22 STL Meshes"] --> RSP["robot_state_publisher (/robot_description + Static TF)"]
    KINE["rviz_robot_simulator.py (Standalone Kinematics) or Gazebo JointStates"] --> RSP
    RSP -->|"TF2 Tree: base_footprint -> base_link -> sensors & trays"| RVIZ["RViz2 (view_robot / mapping / navigation)"]
    KINE -->|"/odom, /scan, /nammy/sim_dimensions"| RVIZ
```

---

## 3. Real Physical Robot vs. Simulation Equivalence

| Element | Real Physical Serving Robot | Simulation (`nammy_description`) |
| :--- | :--- | :--- |
| **Hull & Fairings** | Structural frame, pearl-white head, crimson apron & metal trim | `22` high-detail `.STL` meshes + primitive collision volumes |
| **Drive Train** | Coaxial left/right DC wheels + 4 passive swivel corner casters | `left_wheel_joint` & `right_wheel_joint` (`R = 0.050 m`, `L = 0.380 m`) + `caster_{fl,fr,rl,rr}_link` |
| **Sensor Mounting** | Mechanically bolted housings fixed relative to axle center | Parametric `TF2` links (`laser_frame`, `imu_link`, `camera_link`, `sonar_*`) under REP-103 (`+X` Fwd, `+Y` Left, `+Z` Up) |

---

## 4. Kinematics, Geometry & Coordinate Mathematics

Let wheel radius be $R = 0.050\ \text{m}$, wheel track separation $L = 0.380\ \text{m}$, and half-track radius $b = L/2 = 0.190\ \text{m}$:

- **Physical Envelope:** $0.806\ \text{m (L)} \times 0.581\ \text{m (W)} \times 1.626\ \text{m (H)}$
- **Assembled Gazebo Inertia (`model.sdf`):** $m = 57.93\ \text{kg}$, $\text{CoM} = (-0.0097,\ -0.000013,\ 0.7665)\ \text{m}$, $(I_{xx}, I_{yy}, I_{zz}) = (13.13,\ 13.63,\ 2.16)\ \text{kg}\cdot\text{m}^2$.
- **Wheel Velocity Integration (`rviz_robot_simulator.py`):**

$$v_L = v_x - b\,\omega_z, \qquad v_R = v_x + b\,\omega_z$$

$$\theta_L(t + \Delta t) = \theta_L(t) + \frac{v_L}{R}\,\Delta t, \qquad \theta_R(t + \Delta t) = \theta_R(t) + \frac{v_R}{R}\,\Delta t$$

- **Sensor-to-Floor Mapping (`base_footprint`):** Every scan ray $\mathbf{p}_{\text{lidar}}$ mounted at $(0.215,\ 0.0,\ 0.168)\ \text{m}$ projects cleanly into navigation frame via rigid transform composition $\mathbf{p}_{\text{floor}} = T_{\text{footprint}\leftarrow\text{base}}\,T_{\text{base}\leftarrow\text{lidar}}\,\mathbf{p}_{\text{lidar}}$.

---

## 5. Package Structure (`src/nammy_description`)

| Directory / File | Description |
| :--- | :--- |
| `urdf/nammy_robot.urdf.xacro` | Parametric 1:1 robot model macro defining structural links, wheel joints, inertial tensors & REP-103 sensors |
| `meshes/*.STL` (`22` files) | Visual geometry for chassis, apron, torso, head, visor, trays, brackets, casters, wheels & sensors |
| `config/joint_names.yaml` | Named wheel & chassis joints for state publishing |
| `launch/view_robot.launch.py` | Standalone RViz2 visualizer (`mode:=auto\|sim\|live`, `use_gui:=false\|true`, `sim_scan:=true\|false`) |
| `scripts/rviz_robot_simulator.py` | Integrates `/cmd_vel` into `odom → base_footprint` TF, `/joint_states`, synthetic room `/scan` & dimension callouts |
| `rviz/{view_robot,mapping,navigation}.rviz` | Pre-configured RViz2 profiles across inspection, mapping & navigation |

---

## 6. Build, Launch & Verification Commands

```bash
# Inspect the 1:1 robot model in RViz2 with standalone kinematics & dimension callouts
ros2 launch nammy_description view_robot.launch.py mode:=sim

# Launch interactive wheel joint sliders
ros2 launch nammy_description view_robot.launch.py mode:=sim use_gui:=true
```

---

<div align="center">

**Copyright © 2026 Naman Harshwal. All Rights Reserved.**  
*Software, Autonomy & Simulation Developer: **Naman Harshwal*** · *Hardware, Design Engineer & Owner of Roboroid: **Rajkumar Rao***

</div>

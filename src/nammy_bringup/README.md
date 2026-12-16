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

# `nammy_bringup` — 30 Hz EKF Sensor Fusion & Waypoint Patrols

| Package Metadata | Specification |
| :--- | :--- |
| **ROS 2 Package** | `nammy_bringup` |
| **Build Type** | `ament_cmake` |
| **Subsystem Layer** | State Estimation — Extended Kalman Filter (`robot_localization`) & Base Presets |
| **Primary Config** | `config/ekf.yaml` (`30.0 Hz`, `two_d_mode: true`) |
| **Utilities** | `scripts/waypoint_collector.py` · `scripts/waypoint_follower.py` |

---

## 1. Plain-English Overview & Hospitality Role

Even careful traction wheels slip slightly on smooth hotel marble tiles during loaded turns. **`nammy_bringup`** runs the **Extended Kalman Filter (`EKF`)**—acting as an impartial `30 Hz` mathematical referee that continuously blends raw wheel encoder velocity (`/odom`) with precision inertial orientation & gyro rate (`/imu/data`):
- **Eliminates Corridor Drift:** Prevents cumulative heading errors across long loops between Tables 1–6 and the Kitchen Pass.
- **Zero Sideways Slide Assumption:** Enforces non-holonomic planar constraints (`vy` trust variance `0.005`) so wheel micro-jitters never appear as false lateral sliding.

---

## 2. EKF Fusion Pipeline

```mermaid
flowchart LR
    ODOM["/odom (vx, vy, vyaw) - Twist Cov: 0.05, 0.005, 0.20"] --> EKF["robot_localization EKF (30.0 Hz, two_d_mode: true)"]
    IMU["/imu/data (yaw, vyaw) - Var: 0.01, Gravity Removed"] --> EKF
    EKF -->|"/odometry/filtered"| NAV["SLAM Toolbox / AMCL / Nav2"]
    EKF -->|"TF: odom -> base_footprint"| TF["TF2 Broadcast"]
```

---

## 3. Real Physical Robot vs. Simulation Equivalence

| Element | Real Physical Serving Robot | Simulation (`nammy_bringup`) |
| :--- | :--- | :--- |
| **Wheel Velocity Input** | Encoder tick rates converted into `/odom` velocities | Gazebo `DiffDrive` plugin publishes simulated `/odom` |
| **Inertial Orientation** | 9-Axis MEMS gyro & accelerometer `/imu/data` | Gazebo `Imu` sensor stream on `imu_link` |
| **Filter Node & Params** | Identical `robot_localization` binary & covariance matrices | Exact `config/ekf.yaml` (`30.0 Hz`, `smooth_lagged_data: false`) |

---

## 4. State Vector & Extended Kalman Filter Equations (`config/ekf.yaml`)

Operating in **`two_d_mode: true`** ($z = \phi = \theta = \dot{z} = \dot{\phi} = \dot{\theta} \equiv 0$), the planar 15-state tracker estimates $\mathbf{x}_k = [X, Y, \dots, \psi, \dots, v_x, v_y, \dots, \omega_z, a_x, a_y]^T$:

$$\hat{\mathbf{x}}_{k|k-1} = F(\Delta t)\,\hat{\mathbf{x}}_{k-1|k-1}, \qquad P_{k|k-1} = F\,P_{k-1|k-1}\,F^T + Q$$

$$K_k = P_{k|k-1}\,H^T\left(H\,P_{k|k-1}\,H^T + R\right)^{-1}, \qquad \hat{\mathbf{x}}_{k|k} = \hat{\mathbf{x}}_{k|k-1} + K_k\left(\mathbf{z}_k - H\,\hat{\mathbf{x}}_{k|k-1}\right)$$

| Sensor Source | Fused Components | Variance / Covariance Profile | Physical Interpretation |
| :--- | :--- | :--- | :--- |
| **`odom0`** (`/odom`) | Linear $v_x, v_y$, angular $\omega_z$ | `odom0_twist_covariance`: $0.05,\ 0.005,\ 0.20$ | Trusts forward rolling progress closely; locks sideways $v_y \approx 0$; yields yaw rate to IMU |
| **`imu0`** (`/imu/data`) | Heading $\psi$, gyro $\omega_z$ | $\sigma^2_{\psi} = 0.01,\ \sigma^2_{\omega_z} = 0.01$ (`remove_gravitational_acceleration: true`) | Anchors accurate floor heading across tight banquet turns |

---

## 5. Package Structure (`src/nammy_bringup`)

| File | Responsibility |
| :--- | :--- |
| `config/ekf.yaml` | Production `30.0 Hz` EKF tuning outputting `/odometry/filtered` & `odom → base_footprint` TF |
| `config/nav2_params.yaml` | Baseline Nav2 simulation parameter template |
| `config/slam_toolbox_params.yaml` | Baseline SLAM Toolbox parameter template |
| `scripts/waypoint_collector.py` | Helper utility capturing destination poses from RViz |
| `scripts/waypoint_follower.py` | Multi-waypoint `NavigateThroughPoses` patrol script (`loop_waypoints`, `waypoint_pause_sec`) |

---

## 6. Build, Launch & Verification Commands

```bash
# Inspect fused 30 Hz state estimation output during live Gazebo simulation
ros2 topic echo /odometry/filtered --once

# Dispatch multi-waypoint patrol loop over active Nav2 stack
ros2 run nammy_bringup waypoint_follower.py --ros-args -p loop_waypoints:=true
```

---

<div align="center">

**Copyright © 2026 Naman Harshwal. All Rights Reserved.**  
*Software, Autonomy & Simulation Developer: **Naman Harshwal*** · *Hardware, Design Engineer & Owner of Roboroid: **Rajkumar Rao***

</div>

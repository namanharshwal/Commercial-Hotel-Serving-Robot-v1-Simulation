<!--
  Commercial Hotel Serving Robot v1 — Autonomous Gazebo & ROS 2 Simulation
  Copyright (c) 2026 Naman Harshwal. All Rights Reserved.
  Lead Robotics, Software & Simulation Developer : Naman Harshwal <namanharshwal@gmail.com>
  Hardware, Mechanical Design & Roboroid Owner   : Rajkumar Rao
  License: Proprietary — All Rights Reserved (see LICENSE)
-->

# `nammy_bringup` — Sensor Fusion (EKF), Shared Parameters & Waypoint Patrols

> **Plain-English Summary (For Zero Robotics Background):**  
> Even a careful robot slips slightly on marble hotel tiles when turning with heavy plates, and wheel counters alone gradually drift out of accuracy. `nammy_bringup` runs the **Extended Kalman Filter (EKF)**—the mathematical referee that continuously blends wheel movement speed (`/odom`) with an onboard digital compass & gyroscope (`/imu/data`) `30 times per second` so the robot always has a crisp, drift-free estimate of how far it moved and which direction it is facing. It also stores baseline navigation/SLAM configs and programmable waypoint patrol scripts.

---

## 1. Hotel Service Role: Why Dual-Sensor Fusion Matters

- **Preventing Smooth-Floor Spin Drift:** When Nammy pivots `90°` at the tight Kitchen Pass (`0.85, -1.32`), polished floor friction variations can cause raw wheel odometry to disagree with true rotation by a few degrees. Over a 6-table shift, raw error adds up.
- **Stable Straight Corridors:** Fusing high-precision IMU heading yaw (`σ² = 0.01`) and yaw-rate (`σ² = 0.01`) against wheel forward speed (`vx`) eliminates false sideways curvature (`y`-creep) while preserving fast stop response for tray balance.
- **Patrol Waypoints:** Provides ready-to-adapt multi-point hospitality patrol sequences (`waypoint_collector.py`, `waypoint_follower.py`).

---

## 2. EKF Mathematical Formulation (`config/ekf.yaml`)

`robot_localization`'s `ekf_filter_node` estimates the planar robot state vector `x_k` in **`two_d_mode: true`** (`z`, `roll`, `pitch`, and their rates are locked to `0.0`):

```text
x_k = [ X, Y, 0,  0, 0, ψ,  v_x, v_y, 0,  0, 0, ω_z,  a_x, a_y, 0 ]^T
```

### 2.1 Predict-Update Equations (`30.0 Hz` Continuous Loop)

```text
1. Prediction:   x̂_{k|k-1} = F(Δt) · x̂_{k-1|k-1}
                 P_{k|k-1} = F · P_{k-1|k-1} · F^T + Q

2. Innovation:   y_k = z_k - H · x̂_{k|k-1}
   Kalman Gain:  K_k = P_{k|k-1} · H^T · (H · P_{k|k-1} · H^T + R)^{-1}

3. Update:       x̂_{k|k} = x̂_{k|k-1} + K_k · y_k
                 P_{k|k} = (I - K_k · H) · P_{k|k-1}
```

### 2.2 Exact Verified Fusion Weighting Table (`ekf.yaml`)
| Sensor Topic | Fused Quantities | Diagonal Covariance (`R` / Process Tuning) | Physical Meaning in Hotel Simulation |
|---|---|---|---|
| `/odom` (`odom0`) | Linear velocities `v_x`, `v_y`, angular rate `ω_z` | `odom0_twist_covariance`: `v_x=0.05`, `v_y=0.005`, `ω_z=0.20` | Trusts wheel forward progress strongly; enforces non-holonomic zero sideways slide (`v_y`); treats wheel turn rate conservatively |
| `/imu/data` (`imu0`) | Absolute `ψ` (yaw) & `ω_z` (gyro yaw rate) | `yaw` & `vyaw` variance `0.01`; gravity acceleration removed (`true`) | Locks heading accuracy onto the gyroscope + magnetometer-like orientation reference |
| Output | `/odometry/filtered` + TF `odom → base_footprint` | `publish_tf: true`, `smooth_lagged_data: false` | Publishes smoothed pose at `30 Hz` directly consumed by SLAM, AMCL & Nav2 |

---

## 3. Real Robot vs. Simulation Equivalence

| Component | Real Serving Robot | Gazebo Simulation (`nammy_bringup`) |
|---|---|---|
| **Motion Feedback** | Quadrature wheel encoders (`ticks/rev`) converted into `/odom` velocities | Gazebo `DiffDrive` plugin outputs simulated `/odom` |
| **Inertial Reference** | 9-Axis MEMS IMU (3-axis gyro + 3-axis accelerometer + heading) | Gazebo `Imu` sensor system outputs `/imu/data` on `imu_link` |
| **Sensor Fusion Node** | Identical `robot_localization` EKF binary + same state equations | Exact same `ekf.yaml` (`30.0 Hz`, `two_d_mode: true`) producing `/odometry/filtered` |

---

## 4. Package Files (`src/nammy_bringup`)

| File | Description |
|---|---|
| `config/ekf.yaml` | Production `30 Hz` Extended Kalman Filter tuning fusing `/odom` + `/imu/data` -> `/odometry/filtered` & `odom → base_footprint` TF |
| `config/nav2_params.yaml` | Shared baseline Nav2 parameter template |
| `config/slam_toolbox_params.yaml` | Shared baseline SLAM Toolbox parameter template |
| `scripts/waypoint_collector.py` | Interactive RViz/pose tool to record hotel table poses into route lists |
| `scripts/waypoint_follower.py` | Sends sequential `NavigateThroughPoses` multi-waypoint patrol loops (`loop_waypoints`, `waypoint_pause_sec`) |

```bash
# Monitor the live 30 Hz EKF-filtered robot odometry during navigation
ros2 topic echo /odometry/filtered --once

# Run a multi-waypoint patrol sequence (requires active Nav2 stack)
ros2 run nammy_bringup waypoint_follower.py --ros-args -p loop_waypoints:=true
```

---

<div align="center">

**Copyright © 2026 Naman Harshwal. All Rights Reserved.**  
*Software, Autonomy & Simulation Developer: **Naman Harshwal*** · *Hardware, Design Engineer & Owner of Roboroid: **Rajkumar Rao***

</div>

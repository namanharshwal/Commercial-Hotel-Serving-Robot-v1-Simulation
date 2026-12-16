<!--
  Commercial Hotel Serving Robot v1 — Autonomous Gazebo & ROS 2 Simulation
  Copyright (c) 2026 Naman Harshwal. All Rights Reserved.
  Lead Robotics, Software & Simulation Developer : Naman Harshwal <namanharshwal@gmail.com>
  Hardware, Mechanical Design & Roboroid Owner   : Rajkumar Rao
  License: Proprietary — All Rights Reserved (see LICENSE)
-->

<div align="center">

[← Root README](../../README.md) · [Math & Physics](../../docs/MATHEMATICS_AND_PHYSICS.md) · [Maps Folder](../../maps/README.md) · [Architecture](../../docs/ARCHITECTURE.md)

</div>

---

# `nammy_mapping` — Real-Time 2D Floorplan Generation (Ceres SLAM)

| Package Metadata | Specification |
| :--- | :--- |
| **ROS 2 Package** | `nammy_mapping` |
| **Build Type** | `ament_cmake` |
| **Subsystem Layer** | Mapping — Online Asynchronous `slam_toolbox` Pose-Graph Optimization |
| **Primary Config** | `config/slam_toolbox_sim_params.yaml` (`0.05 m` grid, `CeresSolver`) |
| **Utilities** | `scripts/save_map.py` · `scripts/waypoint_collector.py` · `scripts/rviz_window_helper.py` |

---

## 1. Plain-English Overview & Hospitality Role

Before a robot can run daily food deliveries, it builds a crisp bird's-eye occupancy blueprint showing permanent walls, table bases, columns, and open dining lanes. **`nammy_mapping`** drives **`slam_toolbox`** (*Simultaneous Localization and Mapping*) with zero-distortion Ceres tuning so every hallway and corner aligns cleanly even on the robot's maiden run through Floor 2.

---

## 2. SLAM Pose-Graph Pipeline

```mermaid
flowchart LR
    SCAN["/scan (0.12 - 12.0 m)"] --> MATCH["Correlation Matcher (0.01 m fine grid, 70-scan buffer)"]
    EKF["/odometry/filtered"] --> MATCH
    MATCH --> LOOP["Loop Closure Check (6.0 m search radius, threshold 0.30)"]
    LOOP --> CERES["Ceres Solver (SPARSE_NORMAL_CHOLESKY + LEVENBERG_MARQUARDT)"]
    CERES -->|"/map (0.05 m OccupancyGrid) + TF (map -> odom)"| SAVE["save_map.py (.pgm + .yaml)"]
```

---

## 3. Real Physical Robot vs. Simulation Equivalence

| Aspect | Real Hotel Deployment | Simulation (`nammy_mapping`) |
| :--- | :--- | :--- |
| **Sensor Feed** | Rotating physical 360° laser scanner (`laser_frame`) | Gazebo GPU ray-traced 2D `LaserScan` on `/scan` |
| **Optimization Stack** | Identical `slam_toolbox` Ceres pose-graph optimizer | Exact `slam_toolbox_sim_params.yaml` (`use_sim_time: true`) |
| **Deliverable** | Production `.pgm` + `.yaml` map loaded into Nav2 | `grand_celeste_hotel_f2.{pgm,yaml}` (`675 × 517`, `807.0 m²` mapped cleanly) |

---

## 4. Occupancy Grid & Non-Linear Optimization Math (`slam_toolbox_sim_params.yaml`)

Each $5\ \text{cm} \times 5\ \text{cm}$ floor cell $m_i$ accumulates Bayesian **log-odds** beliefs from laser endpoint hits and free-space ray traversal:

$$l_t(m_i) = l_{t-1}(m_i) + \ln\!\frac{p(m_i \mid z_t)}{1 - p(m_i \mid z_t)} - l_0$$

| Parameter | Calibrated Setting | Mapping Benefit |
| :--- | :---: | :--- |
| `resolution` | `0.05 m/px` | Captures thin chair legs, planters & doorway edges accurately |
| `minimum_travel_distance` / `heading` | `0.08 m` / `0.035 rad` (`2.0°`) | Captures dense keyframes during slow docking approaches |
| `ceres_linear_solver` / `trust_strategy` | `SPARSE_NORMAL_CHOLESKY` / `LEVENBERG_MARQUARDT` | Solves fast sparse graph optimization with `SCHUR_JACOBI` preconditioning |
| `do_loop_closing` / `search_radius` | `true` / `6.0 m` (`threshold: 0.30`) | Eliminates closed-loop drift upon returning to Home Dock (`[0.0, 0.0, 0.0]`) |
| `correlation_search_space_resolution` | `0.01 m` (`1 cm`) | Prevents double-walled mapping distortion |

---

## 5. Package Files & Utilities (`src/nammy_mapping`)

| File | Description |
| :--- | :--- |
| `config/slam_toolbox_sim_params.yaml` | Production Zero-Distortion online async Ceres SLAM configuration |
| `scripts/save_map.py` | Wraps `nav2_map_server map_saver_cli` (`free_thresh:=0.25`, `occupied_thresh:=0.65`) to write `.yaml` + `.pgm` |
| `scripts/waypoint_collector.py` | Captures table coordinates interactively during mapping runs |
| `scripts/rviz_window_helper.py` | Keeps RViz mapping view neatly positioned alongside Gazebo |
| `rviz/mapping.rviz` | RViz2 layout pre-configured for `/map`, `/scan`, TF frames & EKF path |

---

## 6. Build, Launch & Verification Commands

```bash
# Save an active SLAM /map snapshot to disk anytime during mapping
ros2 run nammy_mapping save_map.py hotel_floor_snapshot
```

---

<div align="center">

**Copyright © 2026 Naman Harshwal. All Rights Reserved.**  
*Software, Autonomy & Simulation Developer: **Naman Harshwal*** · *Hardware, Design Engineer & Owner of Roboroid: **Rajkumar Rao***

</div>

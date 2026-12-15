<!--
  Commercial Hotel Serving Robot v1 — Autonomous Gazebo & ROS 2 Simulation
  Copyright (c) 2026 Naman Harshwal. All Rights Reserved.
  Lead Robotics, Software & Simulation Developer : Naman Harshwal <namanharshwal@gmail.com>
  Hardware, Mechanical Design & Roboroid Owner   : Rajkumar Rao
  License: Proprietary — All Rights Reserved (see LICENSE)
-->

# `nammy_mapping` — Real-Time 2D Floorplan Generation (SLAM Toolbox)

> **Plain-English Summary (For Zero Robotics Background):**  
> Before Nammy can take meal orders to Table 4, it needs a black-and-white bird's-eye floorplan showing every solid wall, dining table leg, planter, and open aisle—just like an architect's blueprint. **`nammy_mapping`** turns live 360° laser sweeps into that crisp 2D floorplan in real time using **SLAM** (*Simultaneous Localization and Mapping*): figuring out where it is inside a room while drawing the room at the exact same moment!

---

## 1. Hotel Service Role: Turning Unknown Floors Into Service Maps

When a hotel opens a new wing, rearranges banquet tables, or deploys Nammy for the very first time:
1. Nammy sweeps its virtual 2D laser scanner (`0.12 m – 12.0 m`) while cruising aisles or exploring autonomously.
2. **`slam_toolbox`** stitches overlapping laser snapshots using nonlinear scan-matching and **loop closure** (recognizing a wall it mapped 2 minutes ago so hallways snap cleanly together with zero double-walls).
3. `save_map.py` exports the finished map as a standard `.pgm` image + `.yaml` metadata pair ready for daily food service.

---

## 2. Log-Odds Occupancy Grid & Ceres Optimization Math (`slam_toolbox_sim_params.yaml`)

### 2.1 How Each Laser Ray Paints the Map (`0.05 m × 0.05 m` Cells)
The hotel floor is divided into square `5 cm × 5 cm` pixels. Each pixel `m_i` maintains a Bayesian **log-odds** probability `l_t(m_i)` that an obstacle is inside that square:

```text
l(m_i) = ln( P(occupied) / (1 - P(occupied)) )

Update for each ray:
  - Pixel where laser hits a wall/table:   l_t(m_i) = l_{t-1}(m_i) + l_hit   (darker / occupied)
  - Pixels laser passed freely through:   l_t(m_i) = l_{t-1}(m_i) + l_miss  (white / free aisle)
  - Untouched shadow behind walls:        stays grey / unknown (-1)
```

### 2.2 Non-Linear Ceres Scan Alignment & Loop Closure
Using **Ceres Solver** (`SPARSE_NORMAL_CHOLESKY` linear solver + `SCHUR_JACOBI` preconditioner + `LEVENBERG_MARQUARDT` trust region), every new scan pose `x_t` is aligned against the rolling buffer of `70` nearby scans (`scan_buffer_maximum_scan_distance: 12.0 m`):

| Parameter | Verified Setting | Engineering Purpose |
|---|---|---|
| `resolution` | `0.05 m` (`5 cm/pixel`) | Captures narrow dining chair legs and doorway frames cleanly |
| `minimum_travel_distance` / `heading` | `0.08 m` / `0.035 rad` (`2.0°`) | Captures dense keyframes during slow dock approaches and tight turns |
| `max_laser_range` / `min_laser_range` | `12.0 m` / `0.12 m` | Ignores spurious self-hits on robot brackets while scanning across the full restaurant floor |
| `do_loop_closing` | `true` (`search_radius: 6.0 m`, `threshold: 0.30`) | Eliminates closed-loop drift when returning to the Home Charging Dock |
| `map_start_at_dock` / `pose_topic` | `true` / `/odometry/filtered` | Locks map origin `[0.0, 0.0, 0.0]` squarely onto Nammy's charging dock using EKF pose |
| `correlation_search_space_resolution` | `0.01 m` (`1 cm` fine grid) | Sub-pixel correlation scan matching for crisp straight walls ("Zero Distortion Tuning") |

---

## 3. Real Robot vs. Simulation Equivalence

| Feature | Real Hotel Deployment | Gazebo Simulation (`nammy_mapping`) |
|---|---|---|
| **Sensor Input** | Physical 360° optical LiDAR spinning atop the lower chassis (`0.168 m`) | Gazebo GPU-accelerated `LaserScan` plugin on `/scan` (`frame_id: laser_frame`) |
| **Algorithm** | Exact same `slam_toolbox` Ceres pose-graph optimizer | Exact same `slam_toolbox_sim_params.yaml` (`use_sim_time: true`) |
| **Output Deliverable** | Standard ROS occupancy map stored for Nav2 localization | `grand_celeste_hotel_f2.pgm` + `.yaml` (`675 × 517` cells, `807.0 m²` mapped cleanly) |

---

## 4. Package Files & Utilities (`src/nammy_mapping`)

| File | Description |
|---|---|
| `config/slam_toolbox_sim_params.yaml` | Production Zero-Distortion `slam_toolbox` Ceres solver & loop-closure config |
| `scripts/save_map.py` | Wraps `nav2_map_server map_saver_cli` (`free_thresh_default:=0.25`, `occupied_thresh_default:=0.65`) to save `.yaml` + `.pgm` snapshots |
| `scripts/waypoint_collector.py` | Utility to capture service station coordinates during mapping runs |
| `scripts/rviz_window_helper.py` | Window management helper keeping RViz cleanly positioned alongside Gazebo |
| `rviz/mapping.rviz` | RViz2 layout pre-loaded with OccupancyGrid `/map`, `/scan`, TF frames, and EKF path |

```bash
# Save a live mapped floorplan at any moment during SLAM exploration
ros2 run nammy_mapping save_map.py my_hotel_floorplan
```

---

<div align="center">

**Copyright © 2026 Naman Harshwal. All Rights Reserved.**  
*Software, Autonomy & Simulation Developer: **Naman Harshwal*** · *Hardware, Design Engineer & Owner of Roboroid: **Rajkumar Rao***

</div>

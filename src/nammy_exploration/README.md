<!--
  Commercial Hotel Serving Robot v1 — Autonomous Gazebo & ROS 2 Simulation
  Copyright (c) 2026 Naman Harshwal. All Rights Reserved.
  Lead Robotics, Software & Simulation Developer : Naman Harshwal <namanharshwal@gmail.com>
  Hardware, Mechanical Design & Roboroid Owner   : Rajkumar Rao
  License: Proprietary — All Rights Reserved (see LICENSE)
-->

# `nammy_exploration` — Autonomous Yamauchi Frontier Exploration (Phase A)

> **Plain-English Summary (For Zero Robotics Background):**  
> Instead of making an engineer manually steer the robot with a keyboard through every dining room corner just to map a hotel, **`nammy_exploration`** turns Nammy into a self-guided scout. It looks at its partially finished floorplan, automatically finds the borders between *"places already seen"* and *"unexplored mysteries"* (called **frontiers**), drives safely to inspect every single corner of the restaurant, saves the completed map, and automatically drives itself back home to its charging dock!

---

## 1. Hotel Service Role & Phase A Verified Achievement

When setting up service in a new venue:
- **Zero Human Joystick Needed:** Launch `hotel_explore.launch.py`, and Nammy autonomously discovers the Dining Hall, VIP Suite, Kitchen Pass, Alcoves, and Window Bistro tables.
- **Verified Simulation Benchmark:**
  - **Frontiers Cleared:** **`44 / 44`** (`100%` of Floor 2 restaurant reachable space)
  - **Mapped Area:** **`807.0 m²`**
  - **Recovery Backups Triggered:** **`0`** (zero stuck events or wall contacts)
  - **Autonomous Dock Return Error:** **`2.6 cm` position / `2.0°` heading**

---

## 2. Frontier Detection & Scoring Mathematics (`frontier_explorer.py`)

A **Yamauchi Frontier** is defined morphologically on the `OccupancyGrid` `/map`:

```text
Free Space:  F = { cell | val == 0 }
Unknown:     U = { cell | val == -1 }
Obstacle:    O = { cell | val >= 50 }  -> dilated by safety radius into Safe-Free mask F_safe

Frontier Mask:
  M_frontier = F_safe  ∩  dilate_3x3(U)
```

### 2.1 Clustering, Arc-Splitting & Goal Utility Equation
1. **Connected Components:** `scipy.ndimage.label` groups adjacent frontier cells using 8-connectivity (`min_size = 3` cells).
2. **Sector Splitting for Large Open Regions:** If any frontier cluster exceeds `45` cells (e.g., an open ballroom expanse), it is angularly partitioned by bearing relative to the robot into `4 .. 12` sectors so Nammy sweeps the hall systematically rather than oscillating back and forth.
3. **Proximity & Heading Filter:** Any frontier closer than `0.55 m` with heading offset `< 60°` that offers minimal new information is suppressed once inspected.
4. **Information-vs-Effort Utility Score:** Every candidate centroid at distance `d` (meters) and turn angle `Δθ ∈ [0, π]` (radians) relative to the robot's current heading is ranked by:

```text
Score(c) = (size(c) · 2.5) / [ (1.0 + 1.2 · d) · (1.0 + 3.0 · (Δθ / π)²) ]
```

| Term | Mathematical Effect on Hotel Behavior |
|---|---|
| `size(c) · 2.5` | Prioritizes large unmapped hallways & dining sections before tiny furniture alcoves |
| `1.0 + 1.2 · d` | Prefers nearby frontiers first so the robot doesn't zigzag unnecessarily across the restaurant |
| `1.0 + 3.0 · (Δθ / π)²` | Strongly rewards straight-ahead continuation (`Δθ ≈ 0`), creating smooth cinematic mapping sweeps instead of constant 180° U-turns |

---

## 3. Real Robot vs. Simulation Equivalence

| Aspect | Real Hotel Deployment | Gazebo Simulation (`nammy_exploration`) |
|---|---|---|
| **Exploration Brain** | Runs identically on onboard compute over ROS 2 Nav2 | Exact same `frontier_explorer.py` subscribing to `/map` and sending `NavigateToPose` actions |
| **Collision Protection** | Avoids dining chairs via real-time LiDAR + ultrasonic local costmap | Uses Gazebo `/scan` + Nav2 inflation (`0.65 m` inflation radius) around tables and sofas |
| **Dock Return** | Navigates back to `(0, 0, 0)` home charger at end of mapping tour | Automatically returns to dock and runs map saver when frontier list reaches `0` remaining |

---

## 4. Package Files (`src/nammy_exploration`)

| File | Description |
|---|---|
| `scripts/frontier_explorer.py` | Yamauchi frontier detector, arc-splitter, Nav2 action client, stuck-goal blacklist manager, dock return sequencer & map saver |
| `scripts/rviz_window_helper.py` | Keeps RViz Exploration display cleanly visible during automated mapping demos |
| `config/nav2_params.yaml` | Exploration-profile Nav2 configuration |
| `config/slam_toolbox_params.yaml` | Synchronized SLAM Toolbox config paired with exploration |
| `rviz/exploration.rviz` | RViz2 dashboard highlighting colored frontier target markers, live SLAM grid, robot footprint, and planned path |

```bash
# Launch complete autonomous Yamauchi hotel floor mapping + auto-return
ros2 launch nammy_gazebo hotel_explore.launch.py map_name:=grand_celeste_hotel_f2 return_home:=true
```

---

<div align="center">

**Copyright © 2026 Naman Harshwal. All Rights Reserved.**  
*Software, Autonomy & Simulation Developer: **Naman Harshwal*** · *Hardware, Design Engineer & Owner of Roboroid: **Rajkumar Rao***

</div>

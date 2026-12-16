<!--
  Commercial Hotel Serving Robot v1 — Autonomous Gazebo & ROS 2 Simulation
  Copyright (c) 2026 Naman Harshwal. All Rights Reserved.
  Lead Robotics, Software & Simulation Developer : Naman Harshwal <namanharshwal@gmail.com>
  Hardware, Mechanical Design & Roboroid Owner   : Rajkumar Rao
  License: Proprietary — All Rights Reserved (see LICENSE)
-->

<div align="center">

[← Root README](../../README.md) · [Math & Physics](../../docs/MATHEMATICS_AND_PHYSICS.md) · [Architecture](../../docs/ARCHITECTURE.md) · [Hotel Workflows](../../docs/HOTEL_SERVICE_WORKFLOWS.md)

</div>

---

# `nammy_exploration` — Autonomous Yamauchi Frontier Mapping (Phase A)

| Package Metadata | Specification |
| :--- | :--- |
| **ROS 2 Package** | `nammy_exploration` |
| **Build Type** | `ament_cmake` |
| **Subsystem Layer** | Autonomous Discovery — Yamauchi Frontier Clustering & Auto-Dock Return |
| **Primary Script** | `scripts/frontier_explorer.py` |
| **Verified Performance** | **`44 / 44` frontiers** · **`807.0 m²`** · **`0` recoveries** · **`2.6 cm / 2.0°` dock return** |

---

## 1. Plain-English Overview & Hospitality Role

Rather than manually joystick-driving the robot down every aisle to map a restaurant wing, **`nammy_exploration`** acts as a self-guided architectural scout. It inspects the evolving live `/map`, isolates boundaries separating **known open floor** from **unknown unexplored space** (*frontiers*), sends Nav2 smoothly toward high-gain forward aisles, saves the completed blueprint once `0` reachable frontiers remain, and drives itself back onto the charging pad.

---

## 2. Frontier Discovery & Goal Selection Flow

```mermaid
flowchart LR
    MAP["Live OccupancyGrid (/map)"] --> MASK["Morphological Frontier Extraction (Free & dilate Unknown)"]
    MASK --> CLUST["8-Connected Clustering + Sector Arc Split (>45 cells)"]
    CLUST --> SCORE["Directional Utility Scoring -> Top Candidate"]
    SCORE -->|"NavigateToPose"| NAV["Nav2 A* + DWB Execution"]
    SCORE -->|"0 Frontiers Remaining"| HOME["Auto Return to Dock (2.6 cm) + Save Map"]
```

---

## 3. Real Physical Robot vs. Simulation Equivalence

| Aspect | Real Hotel Deployment | Simulation (`nammy_exploration`) |
| :--- | :--- | :--- |
| **Exploration Planner** | Runs identically atop ROS 2 Nav2 & `slam_toolbox` | Exact `frontier_explorer.py` subscribed to `/map` & TF |
| **Dining Safety Margin** | Protects chairs via inflated local costmap (`0.65 m` radius) | Uses live `/scan` + Nav2 inflation (`0.65 m`) around tables & sofas |
| **Auto-Dock & Save** | Autonomous `(0,0,0)` return & map persistence when complete | Returns cleanly at `2.6 cm / 2.0°` and saves `grand_celeste_hotel_f2` |

---

## 4. Morphological Frontier Extraction & Scoring Math (`frontier_explorer.py`)

Let free space $\mathcal{F} = \{\text{val}=0\}$, unknown cells $\mathcal{U} = \{\text{val}=-1\}$, and obstacles dilated by safety clearance yield safe-free $\mathcal{F}_{\text{safe}}$. **Yamauchi Frontier Cells** satisfy:

$$\mathcal{M}_{\text{frontier}} = \mathcal{F}_{\text{safe}} \cap \operatorname{dilate}_{3\times 3}(\mathcal{U})$$

1. **8-Connected Component Labeling (`scipy.ndimage.label`):** Rejects noise artifacts smaller than `min_size = 3` cells.
2. **Sector Splitting:** Oversized open-ballroom arcs ($> 45$ cells) are partitioned angularly into $4 \dots 12$ sectors for systematic room sweeping.
3. **Proximity Suppression:** Ignores already-inspected nearby cells ($d < 0.55\ \text{m}$ and $|\Delta\theta| < 60^\circ$).
4. **Smooth Sweep Utility Score:** Candidates at Euclidean distance $d$ and relative bearing offset $\Delta\theta \in [0, \pi]$ rank via:

$$\text{Score}(c) = \frac{\text{size}(c) \cdot 2.5}{(1.0 + 1.2\,d)\,\left(1.0 + 3.0\,\left(\frac{\Delta\theta}{\pi}\right)^2\right)}$$

---

## 5. Package Structure (`src/nammy_exploration`)

| File | Description |
| :--- | :--- |
| `scripts/frontier_explorer.py` | Yamauchi frontier detector, arc splitter, Nav2 goal dispatcher, stuck-goal blacklist & dock returner |
| `scripts/rviz_window_helper.py` | Keeps RViz2 exploration dashboard visible cleanly beside Gazebo |
| `config/nav2_params.yaml` | Exploration-tuned Nav2 stack configuration |
| `config/slam_toolbox_params.yaml` | Synchronized SLAM Toolbox config paired with exploration |
| `rviz/exploration.rviz` | Visualizes colored frontier target markers, live `/map`, robot footprint & global plan |

---

## 6. Build, Launch & Verification Commands

```bash
# Execute full Phase A autonomous whole-room SLAM exploration + auto-dock + map saving
ros2 launch nammy_gazebo hotel_explore.launch.py map_name:=grand_celeste_hotel_f2 return_home:=true
```

---

<div align="center">

**Copyright © 2026 Naman Harshwal. All Rights Reserved.**  
*Software, Autonomy & Simulation Developer: **Naman Harshwal*** · *Hardware, Design Engineer & Owner of Roboroid: **Rajkumar Rao***

</div>

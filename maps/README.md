<!--
  Commercial Hotel Serving Robot v1 — Autonomous Gazebo & ROS 2 Simulation
  Copyright (c) 2026 Naman Harshwal. All Rights Reserved.
  Lead Robotics, Software & Simulation Developer : Naman Harshwal <namanharshwal@gmail.com>
  Hardware, Mechanical Design & Roboroid Owner   : Rajkumar Rao
  License: Proprietary — All Rights Reserved (see LICENSE)
-->

<div align="center">

[← Repository Root](../README.md) · [Documentation Index](../docs/README.md) · [Math & Physics](../docs/MATHEMATICS_AND_PHYSICS.md) · [Hotel Workflows](../docs/HOTEL_SERVICE_WORKFLOWS.md)

</div>

---

# Hotel Floor-2 Maps & Service Destinations (`maps/`)

| Metadata | Specification |
| :--- | :--- |
| **Mapped Floor Area** | **`807.0 m²`** glass-enclosed Floor-2 Dining & Lounge Suite |
| **Grid Canvas** | `675 × 517` pixels @ `0.050 m/px` (`33.75 m × 25.85 m`) |
| **Registered Destinations** | `8` named waypoints (`dock`, `kitchen`, `table_1` .. `table_6`) |

> [!NOTE]
> A synchronized runtime copy of these map assets is installed automatically into `nammy_gazebo/share/nammy_gazebo/maps` during `colcon build` so any Ubuntu 24.04 machine launches cleanly without hardcoded workspace paths.

---

## 1. Directory File Inventory

| File | Format | Purpose |
| :--- | :---: | :--- |
| [`grand_celeste_hotel_f2.pgm`](grand_celeste_hotel_f2.pgm) | 8-bit Portable Graymap (`675 × 517`) | Binary occupancy image built autonomously by Frontier SLAM (`0` = wall/obstacle, `254` = navigable free space, `205` = unmapped) |
| [`grand_celeste_hotel_f2.yaml`](grand_celeste_hotel_f2.yaml) | YAML Metadata | Defines pixel resolution (`0.050 m/px`), map origin `[-8.900, -9.908, 0.0]`, and free/occupied thresholds |
| [`hotel_destinations_gazebo.json`](hotel_destinations_gazebo.json) | JSON Dictionary | Maps destination keys (`dock`, `kitchen`, `table_1`..`table_6`) to `[x, y, yaw_rad, "Label"]` |

---

## 2. Pixel-to-World Coordinate Transformation Math

Given `resolution` $r = 0.050\ \text{m/px}$, image height $H = 517\ \text{px}$, and bottom-left origin $(x_0, y_0) = (-8.900,\ -9.908)\ \text{m}$:

$$x_{\text{world}} = x_0 + \text{col} \cdot r, \qquad y_{\text{world}} = y_0 + (H - 1 - \text{row}) \cdot r$$

$$W_{\text{meters}} \times H_{\text{meters}} = (675 \times 0.05) \times (517 \times 0.05) = 33.75\ \text{m} \times 25.85\ \text{m}$$

---

## 3. Registered Service Stations (`hotel_destinations_gazebo.json`)

```json
{
  "dock":    [0.0,   0.0,   0.0,    "HOME CHARGING DOCK"],
  "kitchen": [0.85, -1.32, -1.571,  "CHEF KITCHEN PASS"],
  "table_1": [2.8,   1.85,  1.571,  "TABLE 1 (North-East Banquet)"],
  "table_2": [1.55, -3.2,   0.0,    "TABLE 2 (North-West Bistro)"],
  "table_3": [7.0,  -5.15, -1.571,  "TABLE 3 (Garden Alcove)"],
  "table_4": [4.85,  0.0,   0.0,    "TABLE 4 (VIP Marble Round)"],
  "table_5": [11.5,  1.7,   1.571,  "TABLE 5 (South Banquet Salon)"],
  "table_6": [10.25,-3.2,   0.0,    "TABLE 6 (South Bistro Window)"]
}
```

- **Map-to-World Alignment:** `dock = (0.0, 0.0, 0.0)` in ROS `map` frame corresponds cleanly to Gazebo Floor-2 spawn `(0.00, 8.00, 3.655)` (`yaw = -π/2` facing South into the restaurant suite).

---

## 4. v2 Five-Floor Synchronized Multi-Maps (`maps/v2/`)

All five floors of **Grand Celeste Hotel v2** share an identical `720 × 560 px @ 0.050 m/px` (`36.0 m × 28.0 m`, `origin: [-10.000, -11.000, 0.0]`) grid with unified transform $m_x = 8.0 - w_y,\ m_y = w_x$ (mirrored inside `src/nammy_gazebo/maps/v2/` for `ament_index` portability):

| File | Floor / Elevation | Registered Destinations (`25` Total in `multifloor_destinations_v2.json`) |
| :--- | :---: | :--- |
| `floor_1_lobby.{pgm,yaml}` | F1 · `+0.120 m` | `f1_reception`, `f1_lounge`, `f1_suite_101`, `f1_bistro` |
| `floor_2_dining.{pgm,yaml}` | F2 · `+3.645 m` | `dock`, `f2_kitchen`, `f2_table_1`..`f2_table_6`, `f2_bar` |
| `floor_3_conference.{pgm,yaml}` | F3 · `+7.125 m` | `f3_conference_a`, `f3_podium_coffee`, `f3_study_west`, `f3_banquet_east` |
| `floor_4_suites.{pgm,yaml}` | F4 · `+10.625 m` | `f4_pantry`, `f4_suite_401`..`f4_suite_404` |
| `floor_5_skylounge.{pgm,yaml}` | F5 · `+14.125 m` | `f5_sky_bar`, `f5_lounge_nw`, `f5_spa_reception` |

Regenerate or re-verify BFS navigation reachability across all 25 stations anytime using `python3 tools/generate_v2_floor_maps.py`.

---

## 5. Live-Generated v2 Autonomous SLAM Maps (`maps/v2_slam/`)

Generated autonomously from zero prior maps via `ros2 launch nammy_navigation hotel_multifloor_mapping_v2.launch.py auto_start:=true` (`v2_multifloor_slam_mapper.py`, mirrored under `src/nammy_gazebo/maps/v2_slam/`), saving one clean `slam_toolbox` `.pgm/.yaml` per floor (**`1,513.76 m²`** total, **`40`** frontier goals, **`15/15`** elevator ops, **`0`** stalls, final Floor 2 Home Dock `(-0.001, 7.870)`, `0.0°` yaw error):

| File | Floor | Live Mapped Area | Frontier Goals | Sim Time |
| :--- | :---: | :---: | :---: | :---: |
| `floor_1_lobby_slam.{pgm,yaml}` | **F1** Lobby & Bistro | **`224.69 m²`** | `7/7` | `54.9 s` |
| `floor_2_dining_slam.{pgm,yaml}` | **F2** Dining & Dock | **`474.63 m²`** | `10/10` | `215.5 s` |
| `floor_3_conference_slam.{pgm,yaml}` | **F3** Atrium & Conf | **`246.74 m²`** | `7/7` | `37.2 s` |
| `floor_4_suites_slam.{pgm,yaml}` | **F4** Suites 401–404 | **`250.01 m²`** | `9/9` | `141.8 s` |
| `floor_5_skylounge_slam.{pgm,yaml}` | **F5** Sky Bar & Spa | **`317.69 m²`** | `7/7` | `60.2 s` |

See [`maps/v2_slam/slam_mapping_report.json`](v2_slam/slam_mapping_report.json) for full machine-readable metrics and notes.

---

<div align="center">

**Copyright © 2026 Naman Harshwal. All Rights Reserved.**  
*Software, Autonomy & Simulation Developer: **Naman Harshwal*** · *Hardware, Design Engineer & Owner of Roboroid: **Rajkumar Rao***

</div>

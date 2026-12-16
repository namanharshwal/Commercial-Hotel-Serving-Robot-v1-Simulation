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

<div align="center">

**Copyright © 2026 Naman Harshwal. All Rights Reserved.**  
*Software, Autonomy & Simulation Developer: **Naman Harshwal*** · *Hardware, Design Engineer & Owner of Roboroid: **Rajkumar Rao***

</div>

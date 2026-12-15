<!--
  Commercial Hotel Serving Robot v1 — Autonomous Gazebo & ROS 2 Simulation
  Copyright (c) 2026 Naman Harshwal. All Rights Reserved.
  Lead Robotics, Software & Simulation Developer : Naman Harshwal <namanharshwal@gmail.com>
  Hardware, Mechanical Design & Roboroid Owner   : Rajkumar Rao
  License: Proprietary — All Rights Reserved (see LICENSE)
-->

# Hotel Floor-2 Maps & Service Destinations (`maps/`)

This directory holds the canonical pre-explored 2D occupancy grid map of Floor 2 inside *The Grand Celeste Hotel* and the exact registered coordinates used during automated food service and docking.

*(A synchronized copy is also installed automatically into `nammy_gazebo/share/nammy_gazebo/maps` during `colcon build` so any Ubuntu 24.04 workstation launches cleanly without hardcoded file paths.)*

---

## 1. Files Inside `maps/`

| File | Format | Purpose |
| :--- | :---: | :--- |
| **`grand_celeste_hotel_f2.pgm`** | 8-bit Portable Graymap (`675 × 517` px) | Binary occupancy image built autonomously by Frontier SLAM (`0` black = wall/table leg obstacle, `254` white = navigable free floor, `205` gray = outside/unmapped) |
| **`grand_celeste_hotel_f2.yaml`** | YAML Map Metadata | Links the image resolution (`0.050 m/pixel`) and world origin `[-8.900, -9.908, 0.0]` |
| **`hotel_destinations_gazebo.json`** | JSON Dictionary | Maps named hotel destinations (`dock`, `kitchen`, `table_1`..`table_6`) to `[x, y, yaw_rad, "Label"]` |

---

## 2. Pixel-to-World Coordinate Math

How does ROS 2 convert a black pixel `(col, row)` in `grand_celeste_hotel_f2.pgm` into real meters `(x, y)` inside the Gazebo hotel?

With `resolution` $r = 0.050\ \text{m/px}$, map height $H = 517\ \text{px}$, and bottom-left map origin $(x_0, y_0) = (-8.900,\ -9.908)\ \text{m}$:

$$x_{\text{world}} = x_0 + \text{col} \cdot r$$
$$y_{\text{world}} = y_0 + (H - 1 - \text{row}) \cdot r$$

Each pixel equals a **`5 cm × 5 cm`** square of hotel dining floor, giving a mapped floor canvas of:

$$W_{\text{meters}} \times H_{\text{meters}} = (675 \times 0.05) \times (517 \times 0.05) = 33.75\ \text{m} \times 25.85\ \text{m}$$

Inside this canvas, the glass-enclosed navigable Floor-2 dining suite occupies **`807.0 m²`**.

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

- **Important Coordinate Frame Distinction:**  
  `dock = (0.0, 0.0, 0.0)` in the ROS **`map` frame** corresponds to Gazebo world spawn `(0.00, 8.00, 3.655)` on Floor 2 (`yaw = -π/2` facing South into the dining suite!). That clean `SE(2)` alignment makes `map -> odom` exact right from spawn.

---

*Copyright (c) 2026 Naman Harshwal. All Rights Reserved. | Hardware & Design Engineer / Roboroid Owner: Rajkumar Rao.*

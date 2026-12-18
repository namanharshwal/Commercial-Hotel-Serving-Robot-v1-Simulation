<!--
  Commercial Hotel Serving Robot v2 — Autonomous 5-Floor Gazebo & ROS 2 Simulation
  Copyright (c) 2026 Naman Harshwal. All Rights Reserved.
  Lead Robotics, Software & Simulation Developer : Naman Harshwal <namanharshwal@gmail.com>
  Hardware, Mechanical Design & Roboroid Owner   : Rajkumar Rao
  License: Proprietary — All Rights Reserved (see LICENSE)
-->

<div align="center">

[← Repository Root](../README.md) · [Multi-Floor v2 Guide](../docs/MULTIFLOOR_AND_ELEVATOR_V2.md) · [Maps Index](../maps/README.md)

</div>

---

# World Builder & Multi-Floor Map Generation Tools (`tools/`)

This directory contains the reproducible offline Python generators used to construct the **5-floor Grand Celeste Hotel v2** simulation world and slice synchronized 2D ROS 2 occupancy maps directly from its 3D collision geometry.

| Script | Primary Output | Description |
| :--- | :--- | :--- |
| [`build_hotel_v2_world.py`](build_hotel_v2_world.py) | `src/nammy_gazebo/worlds/grand_luxury_hotel_v2.sdf` | Assembles Floors 1–5 (Lobby, Dining, Atrium Conference, Suites 401–404, Penthouse Sky Bar & Spa), connects `hotel_panoramic_elevator`, places furniture/guests/stations, and emits valid portable `model://` URIs |
| [`generate_v2_floor_maps.py`](generate_v2_floor_maps.py) | `maps/v2/floor_{1..5}_*.{pgm,yaml}` + validation | Parses every wall/furniture/elevator collision prism from `grand_luxury_hotel_v2.sdf` and `~/.gz/fuel`, slices horizontal occupancy maps at each floor elevation (`720 × 560 px @ 0.050 m/px`, `mx = 8.0 - wy, my = wx`), and verifies obstacle clearance & BFS navigation reachability across all **25 stations** |

## Regenerating the v2 World & Synchronized Maps

> [!NOTE]
> Pre-built, verified outputs are already committed in `src/nammy_gazebo/worlds/grand_luxury_hotel_v2.sdf`, `maps/v2/`, and `src/nammy_gazebo/maps/v2/`. Only re-run these generators after modifying floor furniture or destination coordinates.

```bash
# 1. Ensure Gazebo Fuel 3D furniture models are cached locally (~/.gz/fuel)
bash scripts/download_gazebo_assets.sh

# 2. Rebuild the 5-floor Gazebo SDF world (verify nammy_robot URI stays model://nammy_robot)
python3 tools/build_hotel_v2_world.py

# 3. Slice all 5 occupancy grid maps (.pgm/.yaml) and verify BFS station reachability
python3 tools/generate_v2_floor_maps.py

# 4. Sync updated maps into nammy_gazebo share source and rebuild
cp -f maps/v2/* src/nammy_gazebo/maps/v2/
cd ~/ros2_ws && colcon build --symlink-install --packages-select nammy_gazebo
```

---

<div align="center">

**Copyright © 2026 Naman Harshwal. All Rights Reserved.**  
*Software, Autonomy & Simulation Developer: **Naman Harshwal*** · *Hardware, Design Engineer & Owner of Roboroid: **Rajkumar Rao***

</div>

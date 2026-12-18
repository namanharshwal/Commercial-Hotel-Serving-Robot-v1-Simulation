<!--
  Commercial Hotel Serving Robot v1 — Autonomous Gazebo & ROS 2 Simulation
  Copyright (c) 2026 Naman Harshwal. All Rights Reserved.
  Lead Robotics, Software & Simulation Developer : Naman Harshwal <namanharshwal@gmail.com>
  Hardware, Mechanical Design & Roboroid Owner   : Rajkumar Rao
  License: Proprietary — All Rights Reserved (see LICENSE)
-->

<div align="center">

[← Repository Root](../README.md) · [Documentation Index](README.md) · [Architecture](ARCHITECTURE.md) · [Mathematics & Physics](MATHEMATICS_AND_PHYSICS.md) · [Real vs. Simulation](REAL_VS_SIMULATION.md)

</div>

---

# Complete Hotel Service Operations & Shift Workflow Guide

This manual explains **every real-world hotel operation** performed autonomously by the robot during the full simulation shift (`hotel_food_service_showcase.launch.py`), showing step-by-step how perception, navigation, tray payloads, obstacle avoidance, and bussing coordinate seamlessly.

---

## 1. Floor-2 Dining Suite Layout & Registered Stations

All destinations are stored in `maps/hotel_destinations_gazebo.json` (map frame coordinates relative to Home Charging Dock `(0.00, 0.00)`):

| Key | Location Name | Map Pose `(x, y, yaw)` | Clock Heading | Hospitality Purpose |
| :--- | :--- | :---: | :---: | :--- |
| `dock` | Home Charging Dock | `(0.00, 0.00, 0.0°)` | 3 o'clock East | Autonomous standby, post-shift precision return & simulated 24V charging |
| `kitchen` | Chef's Kitchen Pass | `(0.85, -1.32, -90.0°)` | 6 o'clock South | Pick up plated gourmet batches (`T1–T6`) & offload cleared dish stacks on Sanitizing Mat |
| `table_1` | North-East Banquet | `(2.80, 1.85, +90.0°)` | 12 o'clock North | Course 1: `T1 Steak Dinner` delivery (`order_t1_steak_feast`) |
| `table_2` | North-West Bistro | `(1.55, -3.20, 0.0°)` | 3 o'clock East | Course 2: `T2 Cappuccino & Croissant` delivery (`order_t2_coffee_pastry`) |
| `table_3` | Garden Alcove | `(7.00, -5.15, -90.0°)` | 6 o'clock South | Course 4: `T3 Bagel Brunch & Soup` delivery (`order_t3_bagel_brunch`) |
| `table_4` | VIP Marble Round | `(4.85, 0.00, 0.0°)` | 3 o'clock East | Course 3: `T4 VIP Silver Cloche Feast` delivery (`order_t4_vip_cloche`) |
| `table_5` | South Banquet Salon | `(11.50, 1.70, +90.0°)` | 12 o'clock North | Batch 2 Course 5: `T5 Turquoise Salad & Carafe` delivery (`order_t5_salad_carafe`) |
| `table_6` | South Bistro Window | `(10.25, -3.20, 0.0°)` | 3 o'clock East | Batch 2 Course 6: `T6 Gateau & Iced Tumblers` delivery (`order_t6_cake_refreshment`) |

---

## 2. Two-Phase Lifecycle of an Autonomous Hotel Deployment

### Phase A: First-Time Self-Mapping (`ros2 launch nammy_gazebo hotel_explore.launch.py`)
Before serving a single meal in an unfamiliar hotel floor:
1. Robot starts docked on the charging pad and undocks smoothly (`+0.40 m`).
2. **Frontier Explorer (`frontier_explorer.py`)** inspects the live SLAM occupancy map (`/map`), extracts safe free-to-unknown boundary arcs, and picks high-gain forward sweeps.
3. Across **44 / 44** reachable frontiers inside the enclosed `807.0 m²` Floor-2 suite, **Ceres SLAM Toolbox** aligns laser scans without a single Nav2 recovery.
4. Once `0` frontiers remain, the robot self-navigates back onto its initial Dock pose (`2.6 cm`, `2.0°` precision) and saves `grand_celeste_hotel_f2.{pgm,yaml}`.

### Phase B: Full Multi-Course Food Service, Detour & Bussing Shift (`ros2 launch nammy_navigation hotel_food_service_showcase.launch.py`)

```mermaid
flowchart LR
    S1["1. Undock (STANDBY)"] --> S2["2. Kitchen Batch 1 (7.9 cm)"]
    S2 --> S3["3. Serve Table 1 (4.3 cm)"]
    S3 --> S4["4. Cart Yield + Detour -> Table 2"]
    S4 --> S5["5. Table 4 (5.0 cm) & Table 3 (4.9 cm)"]
    S5 --> S6["6. Kitchen Reload (5.4 cm)"]
    S6 --> S7["7. Table 5 (7.0 cm) & Table 6 (7.9 cm)"]
    S7 --> S8["8. Custom-Pin Bussing (5.9 cm) -> Mat (5.3 cm)"]
    S8 --> S9["9. Dock Charge (1.8 cm / 27.65 V)"]
```

The full hospitality shift runs automatically across **9 coordinated operational stages**:

| Stage | Subsystem Actions Executed Live | Measured Outcome |
| :---: | :--- | :--- |
| **1. Shift Startup & Undock** | Sets LED preset `STANDBY`, plays `ready` chime, announces shift start via TTS, captures `(0,0)` dock origin. | Smooth release from Dock |
| **2. Kitchen Course Batch 1 Load** | Navigates to `kitchen` (`f2_kitchen_prep_counter`), loads 4 distinct models onto Upper (`T1`, `T4`) and Lower (`T2`, `T3`) trays under 50 Hz quaternion tracking. | Arrived **`7.9 cm, 2.2°`** |
| **3. Table 1 Steak Delivery** | Approaches North-East Banquet, runs 12 Hz closed-loop clock align, transfers `dish_t1` cleanly onto `f2_table_1`, triggers simulated guest touch confirmation (`arrival` chime + Rainbow LED). | Arrived **`4.3 cm, 1.9°`** |
| **4. Dynamic Luggage Cart Detour** | While transiting `table_1 → table_2`, `hotel_food_service_director.py` spawns `hotel_luggage_cart` directly ahead. Live LiDAR & virtual ultrasonic cones trigger courteous `EMERGENCY_STOP` hold (`Amber` LED), then **Nav2 dynamic costmap replanning** routes smoothly around the cart to `table_2` and places `T2 Cappuccino`. | Safe courteous yield & serve |
| **5. VIP Table 4 & Alcove Table 3** | Serves brushed silver cloche `dish_t4` onto VIP Marble Round (`table_4`) and `dish_t3` onto Garden Alcove (`table_3`), keeping all vision bounding boxes active. | **`5.0 cm, 1.7°`** & **`4.9 cm, 1.6°`** |
| **6. Kitchen Batch 2 Reload** | Returns to Chef's Kitchen Pass, loads `T5 Salad & Carafe` (Upper Center) and `T6 Gateau & Refreshment` (Lower Right). | Arrived **`5.4 cm, 2.0°`** |
| **7. South Banquet & Window Delivery** | Traverses South wing to deliver `T5` onto `f2_table_5` and `T6` onto `f2_table_6`, completing 100% of active dining orders. | **`7.0 cm, 2.1°`** & **`7.9 cm, 1.5°`** |
| **8. Custom Map-Pin Dish Bussing** | Dispatched via arbitrary RViz/ROS coordinate `/nammy/goal_pose` to VIP Lounge pickup pin (`CUSTOM_PIN`), loads `bussing_cleared_stack` onto Lower Tray (`z = 0.7812 m`), returns to `kitchen`, & places cleared dishes cleanly onto the **Sanitizing Mat**. | **`5.9 cm, 1.8°`** pin → **`5.3 cm, 1.1°`** Kitchen Mat |
| **9. Precision Home Dock Charging** | Transitions to `DOCKING` Blue-Cyan pulse, engages 12 Hz closed-loop alignment with 2-on/1-off anti-stiction pulses onto the Home Charging Pad, switches to `CHARGING` Emerald pulse (`27.65 V / +4.20 A`). | Docked **`1.8 cm, 2.0°`** (`30.0 Ah`) |

---

## 3. Manual / Custom Interactive Control in RViz2

When launched with `auto_start:=false` or via `hotel_nav.launch.py`, human operators control the hotel robot directly inside the embedded **Docking Station Panel** in RViz2:
- **Single-Click Station Dispatch:** `HOME DOCK`, `CHEF KITCHEN PASS`, `TABLE 1` – `TABLE 6`
- **Sequential Multi-Table Patrol:** Queue all tables and return cleanly to Dock
- **Interactive 360° Clock Dial (`ClockDirectionWidget`):** Spin dial intuitively (`12h North = 90°`, `3h East = 0°`, `6h South = 270°`, `9h West = 180°`) to set which way the robot's serving trays face seated guests upon arrival!
- **Custom Map Pin (`Publish Point` / `/nammy/goal_pose`):** Click anywhere on the Floor-2 map for on-demand bussing or room-service errands!

---

## 4. v2 Five-Floor Multipurpose Service Shift (`hotel_multifloor_service_v2.launch.py`)

Expanding beyond Floor 2, **v2** runs an autonomous **5-floor shift across 25 mapped stations** (`maps/v2/multifloor_destinations_v2.json`), riding the panoramic glass elevator with Z-aware dual trays and swapping Nav2 occupancy maps live inside the closed cab:

| Leg | Floor Transition | Stations Served & Operations | Elevator Interlock |
| :---: | :---: | :--- | :--- |
| **1** | **F2 Dining** (`+3.645 m`) | `dock → f2_kitchen → f2_table_1 → f2_table_4` (gourmet meal pickup & service) | — |
| **2** | **F2 → F4 Suites** (`+10.625 m`) | `f4_suite_402` espresso delivery, `f4_suite_401` dish bussing, `f4_pantry` drop-off & brunch load | Attempt 1/3 · Map swap `floor_4_suites` |
| **3** | **F4 → F3 Conference** (`+7.125 m`) | Atrium perimeter loop around open void → `f3_conference_a` catering | Attempt 1/3 · Map swap `floor_3_conference` |
| **4** | **F3 → F5 Penthouse** (`+14.125 m`) | `f5_sky_bar` pickup → `f5_lounge_nw` aperitif → `f5_spa_reception` check-in | Attempt 1/3 · Map swap `floor_5_skylounge` |
| **5** | **F5 → F1 Lobby** (`+0.120 m`) | `f1_bistro` pickup → `f1_suite_101` room service → `f1_reception` concierge check-in | Attempt 1/3 · Map swap `floor_1_lobby` |
| **6** | **F1 → F2 Home Dock** (`+3.645 m`) | Return ride, swap back to `floor_2_dining`, auto-dock on Floor 2 Home Pad | Attempt 1/3 · **`DOCKED`** (`20/20` ops, `0` stalls) |

See [**`docs/MULTIFLOOR_AND_ELEVATOR_V2.md`**](MULTIFLOOR_AND_ELEVATOR_V2.md) for full portal geometry, doorway clearance guards, and PID leveling specs.

---

*Copyright (c) 2026 Naman Harshwal. All Rights Reserved. | Hardware & Design Engineer / Roboroid Owner: Rajkumar Rao.*

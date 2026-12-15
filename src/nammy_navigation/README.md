<!--
  Commercial Hotel Serving Robot v1 — Autonomous Gazebo & ROS 2 Simulation
  Copyright (c) 2026 Naman Harshwal. All Rights Reserved.
  Lead Robotics, Software & Simulation Developer : Naman Harshwal <namanharshwal@gmail.com>
  Hardware, Mechanical Design & Roboroid Owner   : Rajkumar Rao
  License: Proprietary — All Rights Reserved (see LICENSE)
-->

# `nammy_navigation` — Autonomous Navigation, Precision Docking, Tray Physics & RViz Plugins

> **Plain-English Summary (For Zero Robotics Background):**  
> **`nammy_navigation`** is the brains and nervous system of the hotel server. Once Nammy has a map, this package figures out *where* the robot currently stands on the map (**AMCL localization**), draws a smooth path around tables, guests, and rogue luggage carts (**Nav2 A\* + DWB planner**), orchestrates multi-table food delivery & dirty-dish bussing shifts (`hotel_food_service_director.py`), keeps two trays of virtual steak dinners and VIP cloches glued horizontally onto the carrying shelves (`50 Hz` quaternion kinematics), parks at tables with centimeter precision (`hotel_docking_server.py`), synthesizes 4-channel ultrasonic + 24V battery telemetry, and provides custom C++ dashboard panels inside RViz2!

---

## 1. Hotel Service Role & Complete Verified Performance

`nammy_navigation` orchestrates the end-to-end luxury dining shift across Floor 2 of *The Grand Celeste*:
1. **Kitchen Pickup:** Leaves the Home Charging Dock, aligns at the Kitchen Pass (`~5–8 cm`), receives loaded orders onto **Upper (`z = 1.062 m`)** & **Lower (`z = 0.781 m`)** trays.
2. **Table-to-Table Gourmet Service (Tables 1–6):** Navigates safely around dining groups, triggers hospitality chimes, status LEDs, and simulated guest touch confirmation (`5 s` timeout fail-safe).
3. **Dynamic Luggage Cart Detour:** When a service luggage cart blocks the `Table 1 → Table 2` aisle, costmap obstacle fusion & DWB trajectory scoring dynamically steer Nammy cleanly around the cart.
4. **Kitchen Reload + Dish Bussing + Precision Charging:** Picks up cleared plate stacks (`bussing_cleared_stack`), drops them at Kitchen Dishwashing, returns to the Charging Dock (`1.8 cm / 2.0°`), and re-engages smart charging (`27.65 V, +4.20 A`).

---

## 2. Core Algorithms & Control Mathematics

### 2.1 Monte Carlo Localization (`amcl` in `config/nav2_sim_params.yaml`)
AMCL maintains `300 – 1,500` weighted pose hypotheses `{(x^[i], y^[i], ψ^[i], w^[i])}` using a **Differential Motion Model** and **Likelihood Field** laser model (`180` beams):

```text
p(z_t | x_t, m) = z_hit · N(d_hit; 0, σ_hit²) + z_rand / z_max
  where z_hit = 0.85,  z_rand = 0.10,  σ_hit = 0.15 m,  pf_err = 0.02,  pf_z = 0.99
```

### 2.2 Global A\* Path Planning & Costmap Safety Buffer
- **Planner:** `NavfnPlanner` (`use_astar: true`, `tolerance: 0.35 m`) refined by `SimpleSmoother` (`max_its: 500`, `tolerance: 1e-10`).
- **Exponential Safety Field:** Around every wall, sofa leg, and ultrasonic point (`robot_radius = 0.42 m`, `inflation_radius = 0.65 m`, `cost_scaling_factor = 5.0`), cell cost decays exponentially so Nammy hugs aisle centerlines instead of scraping corners:

```text
cost(d) = exp( -5.0 · (d - 0.42) ) · 252      for  0.42 m < d ≤ 0.65 m
```

### 2.3 DWB Local Trajectory Critic Scoring (`15.0 Hz`)
At each control cycle (`0.067 s`), DWB forward-simulates `20 × 40 = 800` candidate trajectories over `sim_time = 1.7 s` constrained cleanly for liquid/plate stability (`max_vel_x = 0.34 m/s`, `max_vel_theta = 0.90 rad/s`, `acc_lim_x = 0.40 m/s²`, `decel_lim_x = -0.45 m/s²`, `acc_lim_theta = 1.4 rad/s²`):

```text
Score(v, ω) = 32.0·PathDist + 24.0·PathAlign + 24.0·GoalDist
            + 18.0·RotateToGoal + 16.0·GoalAlign + 0.08·BaseObstacle
```

### 2.4 Precision Table & Dock Alignment (`hotel_docking_server.py`, `12.0 Hz`)
For final `≤ 5 cm` parking accuracy below Nav2's `0.25 m` tolerance, the closed-loop final aligner enters two hysteresis-guarded phases:
- **Position Lock Hysteresis:** Locks when `dist ≤ 0.045 m` (Dock) / `0.090 m` (Tables); unlocks only if `dist > tol + 0.035 m`, preventing rapid cycling.
- **Phase 1 (Approach):** If bearing error `|e_steer| > 0.30 rad`, rotates in place with `ω = clip(1.6 · e_steer, ±0.48)` (min breakaway `0.22 rad/s`); otherwise approaches smoothly at `v = clip(0.85 · d, 0.10, 0.16) m/s` (reversing gently if overshoot exceeds `d ≤ 0.25 m`).
- **Phase 2 (Final Orientation):** Continuous proportional turn for `|e_yaw| > 0.14 rad`; below `0.14 rad`, switches to **anti-stiction `2-on / 1-off` micro-pulses at `±0.28 rad/s`** until `|e_yaw| ≤ 0.044 rad (2.5°)` holds for `≥ 3` consecutive cycles (`0.25 s`).

### 2.5 `50 Hz` Rigid-Body Quaternion Tray Pose Lock (`hotel_food_service_director.py`)
Every `20 ms`, carried dishes track the robot's `base_footprint` quaternion `q_r` via Hamilton product & vector rotation through `/world/grand_luxury_hotel_world/set_pose_vector`:

```text
p_dish = p_robot + R(q_r) · [0.3215, 0, z_tray]^T     (z_low = 0.7812 m, z_up = 1.0620 m)
q_dish = q_r ⊗ q_local_offset
```

### 2.6 Virtual 4-Channel Ultrasonic & 24V Smart Battery Model (`sim_ultrasonic_battery_node.py`)
- **Ultrasonic Cones:** Samples live `/scan` across `±7.5°` (`15°` beamwidth, FOV `0.2618 rad`) along `0°`, `+30°`, `-30°`, and `180°` -> publishes `sensor_msgs/Range` (`0.02 – 3.50 m`) on `sonar/{front,left,right,rear}`.
- **24V LiFePO₄ Pack (`30.0 Ah`):** Draws `I_drive = -(1.4 + 4.8·|v| + 2.2·|ω|) A` during service and charges at `+4.20 A` when `DOCKED`, estimating pack terminal voltage (`~27.65 V` charging) on `/battery_state`.

---

## 3. Package Inventory (`src/nammy_navigation`)

| Directory / File | Description |
|---|---|
| `config/nav2_sim_params.yaml` | Complete AMCL, Costmap2D, Navfn A\*, SimpleSmoother, DWB Controller & Behavior Server parameters |
| `behavior_trees/navigate_{to_pose,through_poses}_smooth.xml` | Custom Nav2 XML behavior trees eliminating unnecessary recovery spins during smooth dining delivery |
| `scripts/hotel_food_service_director.py` | Full multi-stage dining orchestrator: kitchen prep, 50 Hz dual-tray dish kinematics, luggage cart obstacle scenario, guest confirmation, dish bussing & dock return |
| `scripts/hotel_docking_server.py` | Precision `12 Hz` closed-loop table/dock aligner & station destination manager (`dock`, `kitchen`, `table_1..6`, custom pins) |
| `scripts/hotel_autonomous_service.py` | Combined SLAM + table patrol autonomy runner |
| `scripts/sim_ultrasonic_battery_node.py` | Virtual 4-channel ultrasonic cone synthesizer & 24V `30 Ah` smart battery telemetry node |
| `scripts/hotel_rviz_panel.py` & `scripts/waypoint_*.py` | Python service helper panel & patrol waypoint utilities |
| `src/{docking_station_panel,camera_panel,clock_direction_widget}.cpp` | Compiled C++ RViz2 custom operator GUI plugins (`plugins_description.xml`) displaying live docking status, directional cues & segmented camera HUD |
| `launch/hotel_food_service_showcase.launch.py` | Master launch starting Gazebo, AMCL, Nav2, Vision AI, Sonar Fusion, LED, Touch Button, Audio & Food Service Director |
| `launch/hotel_autonomous_service.launch.py` | Autonomous mapping + service sequence launcher |

```bash
# Run the complete showcase food-delivery, cart-avoidance, dish-bussing & charging shift
ros2 launch nammy_navigation hotel_food_service_showcase.launch.py
```

---

<div align="center">

**Copyright © 2026 Naman Harshwal. All Rights Reserved.**  
*Software, Autonomy & Simulation Developer: **Naman Harshwal*** · *Hardware, Design Engineer & Owner of Roboroid: **Rajkumar Rao***

</div>

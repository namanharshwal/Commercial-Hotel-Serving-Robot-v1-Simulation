<!--
  Commercial Hotel Serving Robot v1 — Autonomous Gazebo & ROS 2 Simulation
  Copyright (c) 2026 Naman Harshwal. All Rights Reserved.
  Lead Robotics, Software & Simulation Developer : Naman Harshwal <namanharshwal@gmail.com>
  Hardware, Mechanical Design & Roboroid Owner   : Rajkumar Rao
  License: Proprietary — All Rights Reserved (see LICENSE)
-->

<div align="center">

[← Root README](../../README.md) · [Math & Physics](../../docs/MATHEMATICS_AND_PHYSICS.md) · [Hotel Workflows](../../docs/HOTEL_SERVICE_WORKFLOWS.md) · [Architecture](../../docs/ARCHITECTURE.md)

</div>

---

# `nammy_navigation` — Autonomous Navigation, Docking, Tray Physics & RViz Plugins

| Package Metadata | Specification |
| :--- | :--- |
| **ROS 2 Package** | `nammy_navigation` |
| **Build Type** | `ament_cmake` + C++/Qt5 RViz2 Plugins (`libnammy_navigation_rviz_plugins.so`) |
| **Subsystem Layer** | Core Autonomy — Localization, Planning, Precision Docking, Tray Kinematics & Shift Director |
| **Verified Precision** | Tables **4.3 – 7.9 cm** (`1.1° – 2.2°`) · Dock Lock **1.8 cm / 2.0°** |
| **Master Launch** | `ros2 launch nammy_navigation hotel_food_service_showcase.launch.py` |

---

## 1. Plain-English Overview & Hospitality Role

**`nammy_navigation`** acts as the central autonomy brain and hospitality shift coordinator:
- **Self-Localization & Obstacle Avoidance:** Uses AMCL particle filtering, `NavfnPlanner A*`, `SimpleSmoother`, and `15 Hz` DWB trajectory rollouts to steer cleanly around chairs and unexpected luggage carts without spilling soup or drinks.
- **Chef-to-Table Dual-Tray Shift Orchestration (`hotel_food_service_director.py`):** Loads meals onto Upper (`1.062 m`) & Lower (`0.781 m`) trays at Kitchen Pass, tracks every plated dish at `50 Hz`, serves Tables 1–6, triggers guest touch confirmations, collects cleared dish stacks (`CUSTOM_PIN`), and locks onto the charger.
- **Sub-2 cm Final Docking (`hotel_docking_server.py`):** Closes the last decimeters via a `12 Hz` dual-phase feedback controller.
- **Custom C++/Qt5 RViz2 Operator Panels:** Embeds `DockingStationPanel` (with `360° ClockDirectionWidget`) & `CameraPanel` directly inside RViz2.

---

## 2. Integrated Navigation & Food Service Dataflow

```mermaid
flowchart LR
    MAP["/map + /scan"] --> AMCL["AMCL (300 - 1500 Particles)"]
    SONAR["/sonar/obstacle_cloud"] --> COSTMAP["Global & Local Costmap2D (0.65 m Inflation)"]
    AMCL --> NAV2["Navfn A* + SimpleSmoother + 15 Hz DWB (800 Trajectories)"]
    COSTMAP --> NAV2
    DIR["hotel_food_service_director.py"] -->|"Goals + 50 Hz Tray Pose Lock"| GZ["Gazebo Physics"]
    DIR --> DOCK["hotel_docking_server.py (12 Hz Precision Align)"]
    NAV2 -->|"/cmd_vel"| GZ
    DOCK -->|"/cmd_vel"| GZ
    BAT["sim_ultrasonic_battery_node.py"] -->|"/sonar/* + /battery_state"| UI["RViz2 C++ Panels"]
```

---

## 3. Core Algorithms & Control Mathematics (`nav2_sim_params.yaml`)

### 3.1 AMCL Likelihood Field Localization
Using `DifferentialMotionModel` across $300 \dots 1500$ particles and $180$ laser beams (`pf_err = 0.02`, `pf_z = 0.99`):

$$p(z_t \mid x_t, m) = z_{\text{hit}}\,\mathcal{N}(d_{\text{hit}}; 0, \sigma_{\text{hit}}^2) + \frac{z_{\text{rand}}}{z_{\max}} \qquad (z_{\text{hit}} = 0.85,\ z_{\text{rand}} = 0.10,\ \sigma_{\text{hit}} = 0.15\ \text{m})$$

### 3.2 Exponential Costmap Safety Field & `15 Hz` DWB Scoring
Around every obstacle (`robot_radius = 0.42 m`, `inflation_radius = 0.65 m`, `cost_scaling_factor = 5.0`), cost decays exponentially to keep paths along aisle centerlines:

$$\text{cost}(d) = \exp\!\big(-5.0\,(d - 0.42)\big) \cdot 252 \qquad (0.42\ \text{m} < d \le 0.65\ \text{m})$$

Every cycle at `15.0 Hz`, `DWB` simulates $20 \times 40 = 800$ trajectories over `sim_time = 1.7 s` constrained cleanly (`v_max = 0.34 m/s`, `w_max = 0.90 rad/s`, `a_x = 0.40`, `d_x = -0.45 m/s²`, peak slosh $\le 2.63^\circ$) scored by:

$$J(v, \omega) = 32.0\,\text{PathDist} + 24.0\,\text{PathAlign} + 24.0\,\text{GoalDist} + 18.0\,\text{RotateToGoal} + 16.0\,\text{GoalAlign} + 0.08\,\text{BaseObstacle}$$

### 3.3 `12 Hz` Closed-Loop Docking & Anti-Stiction Pulses (`hotel_docking_server.py`)
- **Position Hysteresis:** Locks at $d \le 0.045\ \text{m}$ (Dock) or $0.090\ \text{m}$ (Tables); unlocks only if $d > \text{tol} + 0.035\ \text{m}$.
- **Phase 1 (Final Approach):** Turns in place at $\operatorname{clip}(1.6\,e_{\text{steer}}, \pm 0.48)$ ($\min 0.22\ \text{rad/s}$) when $|e_{\text{steer}}| > 0.30\ \text{rad}$, else tracks linearly at $\operatorname{clip}(0.85\,d,\ 0.10,\ 0.16)\ \text{m/s}$ (gentle reverse if overshoot reaches $d \le 0.25\ \text{m}$).
- **Phase 2 (Clock Heading Lock):** Inside $|e_{\text{yaw}}| \le 0.14\ \text{rad}$, executes **`2-on / 1-off` anti-stiction pulses at $\pm 0.28\ \text{rad/s}$** until $|e_{\text{yaw}}| \le 0.044\ \text{rad}\ (2.5^\circ)$ holds for $\ge 3$ cycles ($0.25\ \text{s}$).

### 3.4 `50 Hz` Rigid-Body Tray Lock & Virtual `24V` Smart BMS
- **Tray Pose Lock (`hotel_food_service_director.py`):** Updates carried models at $50\ \text{Hz}$ ($\Delta t = 20\ \text{ms}$) onto `x = +0.3215 m`, `z_low = 0.7812 m` / `z_up = 1.0620 m` via $\mathbf{p}_{\text{dish}} = \mathbf{p}_r + R(\mathbf{q}_r)\mathbf{p}_{\text{off}}$ and $\mathbf{q}_{\text{dish}} = \mathbf{q}_r \otimes \mathbf{q}_{\text{off}}$.
- **Battery & Ultrasonic Synthesizer (`sim_ultrasonic_battery_node.py`):** Samples `15°` cones (`0°, +30°, -30°, 180°`) and models `24V 30.0 Ah` LiFePO₄ load $I = -(1.4 + 4.8|v| + 2.2|\omega|)\ \text{A}$ vs. `+4.20 A` smart dock charging (`27.65 V`).

---

## 4. Package Inventory (`src/nammy_navigation`)

| Path | Responsibility |
| :--- | :--- |
| `config/nav2_sim_params.yaml` | Complete AMCL, Costmap2D, Navfn A\*, SimpleSmoother, `15 Hz` DWB & Behavior Server tuning |
| `behavior_trees/navigate_{to_pose,through_poses}_smooth.xml` | Custom Nav2 XML trees suppressing disruptive recovery rotations |
| `scripts/hotel_food_service_director.py` | 9-stage dining orchestrator: kitchen loads, `50 Hz` dual-tray sync, luggage cart test, touch HRI, bussing & dock return |
| `scripts/hotel_docking_server.py` | Precision `12 Hz` closed-loop table/dock aligner & station pose manager |
| `scripts/sim_ultrasonic_battery_node.py` | Virtual 4-channel ultrasonic range synthesizer & `24V 30.0 Ah` smart battery node |
| `scripts/hotel_autonomous_service.py`, `hotel_rviz_panel.py`, `waypoint_*.py` | Autonomous mapping-to-service runner & patrol utilities |
| `src/{docking_station_panel,camera_panel,clock_direction_widget}.cpp` | Compiled C++/Qt5 RViz2 operator HUD plugins (`plugins_description.xml`) |
| `launch/hotel_food_service_showcase.launch.py` | v1 Master showcase launcher starting Gazebo, AMCL, Nav2, Vision, Sonar, LED, Touch, Audio & Food Director |
| `launch/hotel_autonomous_service.launch.py` | SLAM + autonomous service tour launcher |
| `config/nav2_sim_v2_params.yaml` *(v2)* | Tuned 5-floor Nav2 + AMCL parameters for elevator portal entry/exit and multi-map resets |
| `rviz/navigation_v2.rviz` *(v2)* | Multi-floor RViz2 HUD with live 3D AR camera frustum, floor overlays & custom panels |
| `scripts/v2_elevator_controller.py` *(v2)* | Safety-interlocked elevator controller (`±2.5 mm` settle, `0.82 m` door stroke, `/v2/elevator/*`) |
| `scripts/v2_multimap_manager.py` *(v2)* | Runtime `/map_server/load_map` hot-swap, costmap reset & AMCL re-seed (`/v2/multimap/*`) |
| `scripts/v2_multifloor_service_director.py` *(v2)* | Full 5-floor shift director (`F2→F4→F3→F5→F1→F2`), doorway clearance guard & 50 Hz Z-aware tray sync |
| `launch/hotel_multifloor_service_v2.launch.py` *(v2)* | Master v2 launcher orchestrating all 5 floors, elevator, multi-map swap, AR vision & service shift |
| `rviz/mapping_v2.rviz` *(v2 SLAM)* | Robot-centered live SLAM RViz2 layout with `/exploration/frontiers` markers & 3D AR frustum |
| `scripts/v2_multifloor_slam_mapper.py` *(v2 SLAM)* | Per-floor isolated `slam_toolbox` lifecycle, Yamauchi frontiers, stepped-hop portal return & `map_saver_cli` |
| `launch/hotel_multifloor_mapping_v2.launch.py` *(v2 SLAM)* | Complete autonomous 5-floor mapping launch (`F2→F4→F3→F5→F1→F2 Home Dock`) |

---

## 5. Build, Launch & Verification Commands

```bash
# v2 SLAM: Autonomously map all 5 hotel floors from zero & return to Floor 2 Home Dock
ros2 launch nammy_navigation hotel_multifloor_mapping_v2.launch.py auto_start:=true

# v2 Service: Run complete 5-floor autonomous service shift with panoramic elevator & live AR vision
ros2 launch nammy_navigation hotel_multifloor_service_v2.launch.py

# v1: Run single-floor food delivery, cart detour, bussing & charging showcase
ros2 launch nammy_navigation hotel_food_service_showcase.launch.py
```

---

<div align="center">

**Copyright © 2026 Naman Harshwal. All Rights Reserved.**  
*Software, Autonomy & Simulation Developer: **Naman Harshwal*** · *Hardware, Design Engineer & Owner of Roboroid: **Rajkumar Rao***

</div>

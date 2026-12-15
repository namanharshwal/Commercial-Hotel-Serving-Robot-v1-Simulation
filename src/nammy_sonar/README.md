<!--
  Commercial Hotel Serving Robot v1 — Autonomous Gazebo & ROS 2 Simulation
  Copyright (c) 2026 Naman Harshwal. All Rights Reserved.
  Lead Robotics, Software & Simulation Developer : Naman Harshwal <namanharshwal@gmail.com>
  Hardware, Mechanical Design & Roboroid Owner   : Rajkumar Rao
  License: Proprietary — All Rights Reserved (see LICENSE)
-->

# `nammy_sonar` — 4-Channel Ultrasonic Safety Shield & PointCloud2 Fusion

> **Plain-English Summary (For Zero Robotics Background):**  
> Even the best spinning laser beam can pass straight through a floor-to-ceiling **glass hotel wall** or skim *over* a low floor curb or child's shoe. **`nammy_sonar`** acts like dolphin echolocation around Nammy's bumper (`z = 3.5 cm` above the floor): it combines 4 directional sound-cone sensors—**Front, Front-Left, Front-Right, and Rear**—into a 3D dot cloud (`PointCloud2`) fed straight into the navigation safety layer, and triggers an instant **emergency brake signal** if any object gets closer than **`15 cm`**!

---

## 1. Hotel Service Role: Why Sound Sensors Complement Laser Scanners

1. **Glass Storefronts & Mirrors:** Real acoustic sound waves bounce off clear glass and mirrors cleanly where optical laser rays can transmit right through. Even inside Gazebo where optical glass geometry is enclosed, running the full 4-cone `sonar_fusion_node` guarantees identical safety pipeline behavior across sim and deployment.
2. **Low Bumper Protection (`z = 0.035 m`):** Guards the lower wheel apron (`0°`, `+30°`, `-30°`) when threading between narrow dining chairs and guards behind (`180°`) during reverse dock/table pull-backs.
3. **Hard Reflex Safety Interlock:** Publishes `Bool` `True` on `nammy/sonar_safety_stop` at **`20 Hz`** whenever `0.02 m < r < 0.15 m`.

---

## 2. Beam-Cone Geometry & 3D `PointCloud2` Conversion Math (`sonar_fusion_node.py`)

Each ultrasonic sensor covers a `15°` conical field of view (`fov = 0.2618 rad`), mounted relative to `base_link`:

| Channel | Topic | Mount Offset `(x, y, z) [m]` | Aim Angle `ψ_s` | Coverage Role |
|---|---|---|---|---|
| **Front** | `sonar/front` | `(0.250, 0.000, 0.035)` | `0°` (`0.0 rad`) | Direct bumper approach & cart bumper shield |
| **Front-Left** | `sonar/left` | `(0.225, +0.125, 0.035)` | `+30°` (`+π/6`) | Left chair leg & table corner clearance |
| **Front-Right** | `sonar/right` | `(0.225, -0.125, 0.035)` | `-30°` (`-π/6`) | Right aisle curb & diner seating clearance |
| **Rear** | `sonar/rear` | `(-0.250, 0.000, 0.035)` | `180°` (`π rad`) | Backing away from tables / charging dock protection |

At **`20.0 Hz`** (`Δt = 0.05 s`), for every valid reading `0.02 m < r < 3.50 m`, the fusion node fans out `N = 5` arc points across `[ψ_s - fov/2, ψ_s + fov/2]` so Nav2's costmap registers the true angular width of a sound cone rather than a single razor-thin dot:

```text
θ_i = ψ_s - (0.2618 / 2) + (i / (N - 1)) · 0.2618      for i = 0, ..., 4

p_x,i = s_x + r · cos(θ_i)
p_y,i = s_y + r · sin(θ_i)
p_z,i = s_z = 0.035 m        (packed into FLOAT32 PointCloud2 in frame base_link)
```

> **Clean Stale-Point Clearing:** When all 4 channels read clear (`r ≥ 3.50 m`), the node continues publishing an empty `PointCloud2` at `20 Hz` so RViz2 and Nav2 drop old obstacle points immediately.

---

## 3. Real Robot vs. Simulation Equivalence

| Aspect | Real Physical Serving Robot | Simulation (`nammy_sonar` + `sim_ultrasonic_battery_node.py`) |
|---|---|---|
| **Transducers** | 4 bumper-mounted ultrasonic rangefinders firing sequential ping bursts | Synthesizes realistic `15°` cone `sensor_msgs/Range` streams with `0.18 m` bumper offset compensation |
| **Fusion Package** | Exact same `sonar_fusion_node` generating `sonar/obstacle_cloud` & `nammy/sonar_safety_stop` | Identical binary logic, `0.15 m` critical threshold, and `PointCloud2` layout (`point_step = 12` bytes) |

---

## 4. Package Files & Quick Launch (`src/nammy_sonar`)

| File | Description |
|---|---|
| `nammy_sonar/sonar_fusion_node.py` | 4-channel ultrasonic `Range → PointCloud2` converter & `< 15 cm` safety stop node |
| `launch/sonar.launch.py` | Standalone launcher (`critical_stop_distance:=0.15`, `max_detection_range:=3.50`, `points_per_cone:=5`) |

```bash
ros2 launch nammy_sonar sonar.launch.py
```

---

<div align="center">

**Copyright © 2026 Naman Harshwal. All Rights Reserved.**  
*Software, Autonomy & Simulation Developer: **Naman Harshwal*** · *Hardware, Design Engineer & Owner of Roboroid: **Rajkumar Rao***

</div>

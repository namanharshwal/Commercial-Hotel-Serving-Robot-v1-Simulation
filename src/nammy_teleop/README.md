<!--
  Commercial Hotel Serving Robot v1 — Autonomous Gazebo & ROS 2 Simulation
  Copyright (c) 2026 Naman Harshwal. All Rights Reserved.
  Lead Robotics, Software & Simulation Developer : Naman Harshwal <namanharshwal@gmail.com>
  Hardware, Mechanical Design & Roboroid Owner   : Rajkumar Rao
  License: Proprietary — All Rights Reserved (see LICENSE)
-->

# `nammy_teleop` — Safe Manual Keyboard Control & Spill-Safe Dead-Man Switch

> **Plain-English Summary (For Zero Robotics Background):**  
> Even a fully autonomous robot occasionally needs a human bellhop or engineer to steer it manually—such as driving onto a service elevator or testing how smoothly it rounds corners with loaded trays. **`nammy_teleop`** lets you drive Nammy gently using normal arrow keys or `WASD`, includes **5 calibrated speed gears** (from super-slow tabletop alignment at `5 cm/s` up to fast hallway cruise at `45 cm/s`), and automatically hits the brakes within **0.2 seconds** (`deadman_hold_timeout = 0.20 s`) the moment you lift your fingers off the keyboard!

---

## 1. Hotel Service Controls & Calibrated Speed Gears (`teleop_keyboard.py`)

| Key Bindings | Driving Motion |
|---|---|
| **`W` / `I` / `↑`** | Drive forward smoothly |
| **`S` / `K` / `↓`** | Reverse straight backward |
| **`A` / `J` / `←`** | Counter-clockwise turn in place (`+ω`) |
| **`D` / `L` / `→`** | Clockwise turn in place (`-ω`) |
| **`Q`/`E` or `U`/`O`** | Gentle forward arcs (`+v, ±0.5·ω`) |
| **`Space` / `X`** | Instant zero-velocity emergency stop (`v = 0, ω = 0`) |
| **`+` / `-` or `1`–`5`** | Step between the 5 precision hotel speed gears |

### 1.1 Differential-Drive Spin Coupling (`TRACK_WIDTH_M = 0.380 m`)
To keep wheel contact predictable when turning in tight dining aisles, angular velocity is coupled directly to the linear preset speed across the robot's half-track (`HALF_TRACK_M = 0.190 m`):

```text
ω_preset = v_preset / 0.190     [rad/s]
```

| Preset Gear | Linear Speed `v` | Angular Rate `ω` | Recommended Hotel Use Case |
|---|---|---|---|
| **1 — Crawl** | `0.05 m/s` (`5 cm/s`) | `0.26 rad/s` (`15°/s`) | Final millimeter table/dock approach with tall flutes |
| **2 — Precision** | `0.12 m/s` (`12 cm/s`) | `0.63 rad/s` (`36°/s`) | Squeezing between banquet seating aisles |
| **3 — Normal Cruise** | `0.20 m/s` (`20 cm/s`) | `1.05 rad/s` (`60°/s`) | Everyday lobby & hallway driving |
| **4 — Brisk Service** | `0.32 m/s` (`32 cm/s`) | `1.68 rad/s` (`96°/s`) | Unloaded return runs to Kitchen Pass |
| **5 — Max Speed** | `0.45 m/s` (`45 cm/s`) | `2.37 rad/s` (`136°/s`) | Wide open empty corridor transit |

---

## 2. Spill-Safe `0.20 s` Dead-Man Watchdog & Slew Ramping

To stop a runaway key-repeat from ramming furniture, `teleop_keyboard.py` implements two safety layers:
1. **Dead-Man Hold Timeout (`0.20 s`):** Publishes `Twist` only while active key events refresh the `0.20 s` hold timer; releasing keys immediately targets zero speed.
2. **Smooth Slew-Rate Acceleration Limiting:** Ramps actual published `(v, ω)` smoothly rather than stepping instantaneously, preventing sloshing soup bowls or toppling cloches.

---

## 3. Real Robot vs. Simulation Equivalence

| Feature | Real Physical Robot | Simulation (`nammy_teleop`) |
|---|---|---|
| **Command Channel** | Publishes standard `geometry_msgs/Twist` on `/cmd_vel` to wheel motor driver | Identical `/cmd_vel` topic bridged cleanly into Gazebo Harmonic `DiffDrive` plugin (`ROS_TO_GZ`) |
| **Convenience Wrapper** | Identical keyboard client over SSH or local console | Run directly via `ros2 run nammy_teleop teleop_keyboard` or `scripts/manual_teleop.sh` |

```bash
# Start interactive precision manual teleop
ros2 run nammy_teleop teleop_keyboard
# Or via convenience launcher helper:
./scripts/manual_teleop.sh
```

---

<div align="center">

**Copyright © 2026 Naman Harshwal. All Rights Reserved.**  
*Software, Autonomy & Simulation Developer: **Naman Harshwal*** · *Hardware, Design Engineer & Owner of Roboroid: **Rajkumar Rao***

</div>

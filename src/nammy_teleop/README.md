<!--
  Commercial Hotel Serving Robot v1 — Autonomous Gazebo & ROS 2 Simulation
  Copyright (c) 2026 Naman Harshwal. All Rights Reserved.
  Lead Robotics, Software & Simulation Developer : Naman Harshwal <namanharshwal@gmail.com>
  Hardware, Mechanical Design & Roboroid Owner   : Rajkumar Rao
  License: Proprietary — All Rights Reserved (see LICENSE)
-->

<div align="center">

[← Root README](../../README.md) · [Math & Physics](../../docs/MATHEMATICS_AND_PHYSICS.md) · [Architecture](../../docs/ARCHITECTURE.md) · [Real vs. Simulation](../../docs/REAL_VS_SIMULATION.md)

</div>

---

# `nammy_teleop` — Safe Manual Control & Spill-Safe Dead-Man Switch

| Package Metadata | Specification |
| :--- | :--- |
| **ROS 2 Package** | `nammy_teleop` |
| **Build Type** | `ament_python` |
| **Subsystem Layer** | Manual Operations — Spill-Safe Keyboard Controller |
| **Primary Node** | `teleop_keyboard` (`5` speed gears, `0.20 s` dead-man brake) |
| **Convenience Script** | `./scripts/manual_teleop.sh` |

---

## 1. Plain-English Overview & Hospitality Role

During facility testing, elevator staging, or manual floor inspections, engineers need gentle manual steering with instant braking if a key is released. **`nammy_teleop`** provides tactile keyboard driving (`WASD` / `IJKL` / Arrow keys), **5 calibrated speed presets** (`0.05 – 0.45 m/s`), smooth acceleration ramping to prevent beverage spills, and an automatic **`0.20 s` dead-man cutoff**.

---

## 2. Manual Control Dataflow

```mermaid
flowchart LR
    KEY["Keyboard Input (WASD / Arrows / 1-5 / Space)"] --> WATCH["Dead-Man Watchdog (0.20 s Hold) + Slew Ramp"]
    WATCH --> COUPLE["Track-Coupled Diff-Drive Scaling (omega = v / 0.190)"]
    COUPLE -->|"/cmd_vel (geometry_msgs/Twist)"| GZ["Gazebo DiffDrive (ROS_TO_GZ Bridge)"]
```

---

## 3. Real Physical Robot vs. Simulation Equivalence

| Feature | Real Physical Serving Robot | Simulation (`nammy_teleop`) |
| :--- | :--- | :--- |
| **Command Interface** | Publishes standard `geometry_msgs/Twist` onto `/cmd_vel` | Identical `/cmd_vel` bridged directly into Gazebo Harmonic `DiffDrive` |
| **Operator Habits** | Same 5 precision speed gears, slewed braking & `Space` E-Stop | Works identically across real robot console and virtual hotel world |

---

## 4. Differential-Drive Gear Coupling & Slew Safety (`teleop_keyboard.py`)

To match linear rolling motion during pure turns around track separation $L = 0.380\ \text{m}$ (half-track $b = L/2 = 0.190\ \text{m}$), preset turn velocity scales cleanly via:

$$\omega_{\text{preset}} = \frac{v_{\text{preset}}}{b} = \frac{v_{\text{preset}}}{0.190\ \text{m}} \quad [\text{rad/s}]$$

| Gear | Linear $v_{\text{preset}}$ | Coupled Turn $\omega_{\text{preset}}$ | Hospitality Scenario | Key Controls |
| :---: | :---: | :---: | :--- | :--- |
| **1** | `0.05 m/s` | `0.26 rad/s` | Sub-centimeter charger & tray alignment | **`W / I / ↑`**: Forward · **`S / K / ↓`**: Reverse |
| **2** | `0.12 m/s` | `0.63 rad/s` | Tight dining chair & banquet aisles | **`A / J / ←`**: Spin Left · **`D / L / →`**: Spin Right |
| **3** | `0.20 m/s` | `1.05 rad/s` | Standard hotel lobby cruise | **`Q,E` / `U,O`**: Smooth Forward Arcs |
| **4** | `0.32 m/s` | `1.68 rad/s` | Unloaded fast return runs | **`+` / `-` or `1`–`5`**: Gear Selection |
| **5** | `0.45 m/s` | `2.37 rad/s` | Empty wide corridor transit | **`Space` / `X`**: Zero-Velocity Brake (`0.20 s` Dead-Man) |

---

## 5. Package Structure & Usage

| File | Responsibility |
| :--- | :--- |
| `nammy_teleop/teleop_keyboard.py` | Terminal keyboard listener, 5-gear track coupling, slew limiter & `0.20 s` dead-man safety cutoff |
| `setup.py` / `package.xml` | Installs `teleop_keyboard` ROS 2 console entry point (`ament_python`) |

---

## 6. Build, Launch & Verification Commands

```bash
# Run spill-safe keyboard manual driving directly
ros2 run nammy_teleop teleop_keyboard

# Or use helper wrapper script from repository root
bash scripts/manual_teleop.sh
```

---

<div align="center">

**Copyright © 2026 Naman Harshwal. All Rights Reserved.**  
*Software, Autonomy & Simulation Developer: **Naman Harshwal*** · *Hardware, Design Engineer & Owner of Roboroid: **Rajkumar Rao***

</div>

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

# `nammy_sonar` — 4-Channel Ultrasonic Shield & PointCloud2 Fusion

| Package Metadata | Specification |
| :--- | :--- |
| **ROS 2 Package** | `nammy_sonar` |
| **Build Type** | `ament_python` |
| **Subsystem Layer** | Low-Level Safety — Ultrasonic Range Fusion & `< 0.15 m` Reflex Interlock |
| **Primary Node** | `sonar_fusion_node` (`20.0 Hz`) |
| **Primary Launch** | `ros2 launch nammy_sonar sonar.launch.py` |

---

## 1. Plain-English Overview & Hospitality Role

Acoustic sound waves reflect off glass doors, hotel mirrors, and low bumper obstacles (`z = 0.035 m`) that optical laser rays can miss or pass through. **`nammy_sonar`** acts like dolphin echolocation around Nammy's skirt: merging 4 directional ultrasonic cones (**Front, Front-Left, Front-Right, Rear**) at `20 Hz` into a Nav2-compatible `PointCloud2` safety cloud and asserting an instant reflex stop flag whenever an object enters **`0.15 m`**.

---

## 2. Ultrasonic Fusion Pipeline

```mermaid
flowchart LR
    CH["sonar/{front,left,right,rear} (sensor_msgs/Range, 15° FOV)"] --> SF["sonar_fusion_node (20.0 Hz)"]
    SF -->|"Any range < 0.15 m"| STOP["nammy/sonar_safety_stop (Bool)"]
    SF -->|"5-Point Cone Arcs -> base_link"| CLOUD["sonar/obstacle_cloud (PointCloud2)"]
    CLOUD --> COSTMAP["Nav2 Costmap Obstacle Layer"]
```

---

## 3. Real Physical Robot vs. Simulation Equivalence

| Aspect | Real Physical Serving Robot | Simulation (`nammy_sonar` + `sim_ultrasonic_battery_node`) |
| :--- | :--- | :--- |
| **Acoustic Transducers** | 4 bumper ultrasonic sensors firing timed acoustic pings | Synthesizes `15°` cone `sensor_msgs/Range` readings from `/scan` with `0.18 m` bumper offset |
| **Fusion & Interlock** | Identical `sonar_fusion_node` outputting `PointCloud2` & safety boolean | Same node, thresholds (`0.15 m` stop, `3.50 m` max), and stale-point clearing logic |

---

## 4. Beam-Cone Geometry & 3D Arc Projection Math (`sonar_fusion_node.py`)

Mounted around `base_link` (`z_s = 0.035 m`, beamwidth $\text{FOV} = 0.2618\ \text{rad} = 15^\circ$), each channel generates $N = 5$ arc points:

| Channel | Topic | Mount $(s_x, s_y, s_z)\ [\text{m}]$ | Aim Angle $\psi_s$ |
| :--- | :--- | :---: | :---: |
| **Front** | `sonar/front` | $(+0.250,\ 0.000,\ 0.035)$ | $0^\circ\ (0\ \text{rad})$ |
| **Front-Left** | `sonar/left` | $(+0.225,\ +0.125,\ 0.035)$ | $+30^\circ\ (+\pi/6)$ |
| **Front-Right** | `sonar/right` | $(+0.225,\ -0.125,\ 0.035)$ | $-30^\circ\ (-\pi/6)$ |
| **Rear** | `sonar/rear` | $(-0.250,\ 0.000,\ 0.035)$ | $180^\circ\ (\pi\ \text{rad})$ |

$$\theta_i = \psi_s - \frac{\text{FOV}}{2} + \frac{i}{N - 1}\,\text{FOV} \quad (i = 0 \dots 4), \qquad \begin{bmatrix} p_{x,i} \\ p_{y,i} \\ p_{z,i} \end{bmatrix} = \begin{bmatrix} s_x + r\cos\theta_i \\ s_y + r\sin\theta_i \\ s_z \end{bmatrix}$$

> [!NOTE]
> When all 4 sensors read clear ($r \ge 3.50\ \text{m}$), `sonar_fusion_node` continues publishing an empty `PointCloud2` at `20 Hz` so Nav2 costmaps expire stale points instantaneously.

---

## 5. Package Structure & Parameters

| File / Parameter | Role / Default | Description |
| :--- | :---: | :--- |
| `nammy_sonar/sonar_fusion_node.py` | Console Node | `20 Hz` `Range → PointCloud2` converter (`point_step = 12` bytes, `<fff` FLOAT32) |
| `launch/sonar.launch.py` | Launch File | Starts `sonar_fusion_node` cleanly |
| `critical_stop_distance` | `0.15 m` | Triggers `nammy/sonar_safety_stop = True` |
| `max_detection_range` / `points_per_cone` | `3.50 m` / `5` | Maximum sonar reach and angular beam discretization |

---

## 6. Build, Launch & Verification Commands

```bash
# Start 4-channel ultrasonic fusion node
ros2 launch nammy_sonar sonar.launch.py
```

---

<div align="center">

**Copyright © 2026 Naman Harshwal. All Rights Reserved.**  
*Software, Autonomy & Simulation Developer: **Naman Harshwal*** · *Hardware, Design Engineer & Owner of Roboroid: **Rajkumar Rao***

</div>

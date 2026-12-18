<!--
  Commercial Hotel Serving Robot v1 — Autonomous Gazebo & ROS 2 Simulation
  Copyright (c) 2026 Naman Harshwal. All Rights Reserved.
  Lead Robotics, Software & Simulation Developer : Naman Harshwal <namanharshwal@gmail.com>
  Hardware, Mechanical Design & Roboroid Owner   : Rajkumar Rao
  License: Proprietary — All Rights Reserved (see LICENSE)
-->

<div align="center">

[← Repository Root](../README.md) · [Documentation Index](README.md) · [Architecture](ARCHITECTURE.md) · [Real vs. Simulation](REAL_VS_SIMULATION.md) · [Hotel Workflows](HOTEL_SERVICE_WORKFLOWS.md)

</div>

---

# Complete Physics, Kinematics & Mathematics Reference

This guide derives every equation governing how **Commercial Hotel Serving Robot v1** moves, balances dual-tray food loads, fuses sensor streams, maps unknown rooms, avoids unexpected hotel obstacles, tracks plated dishes at 50 Hz, and docks autonomously within sub-2 cm precision.

---

## 1. Robot Coordinate Convention & Physical Constants

All frames obey the **ROS REP-103** right-handed Cartesian convention:
- **`+X`**: Forward (robot nose / direction of forward travel)
- **`+Y`**: Left (port side)
- **`+Z`**: Upward (perpendicular to the hotel floor)

From `src/nammy_description/urdf/nammy_robot.urdf.xacro` and `src/nammy_gazebo/models/nammy_robot/model.sdf`:

| Parameter | Symbol | Exact Value | Physical Meaning |
| :--- | :---: | :---: | :--- |
| **Overall Bounding Envelope** | $L_b \times W_b \times H_b$ | $0.806 \times 0.581 \times 1.626\ \text{m}$ | Full 1:1 CAD production humanoid hull + trays |
| **Wheel Track Separation** | $L$ | $0.380\ \text{m}$ | Distance between left ($y=+0.190\text{ m}$) and right ($y=-0.190\text{ m}$) drive wheels |
| **Half-Track Radius** | $b = L/2$ | $0.190\ \text{m}$ | Turning lever arm |
| **Drive Wheel Radius** | $R$ | $0.050\ \text{m}$ | Diameter $0.100\ \text{m}$ touching ground at $z=0$ |
| **Lumped Base Mass** | $m$ | $57.93\ \text{kg}$ | Chassis, column, internal structural plates, display & trays |
| **Center of Mass** | $(x_{\text{com}}, y_{\text{com}}, z_{\text{com}})$ | $(-0.0097, 0.0000, 0.7665)\ \text{m}$ | Balanced nearly dead-center over the wheel axis |
| **Principal Moments of Inertia** | $(I_{xx}, I_{yy}, I_{zz})$ | $(13.13,\ 13.63,\ 2.16)\ \text{kg}\cdot\text{m}^2$ | Roll ($xx$), Pitch ($yy$), and Yaw ($zz$) rotational inertia |
| **Tray Mounting Offset** | $x_{\text{tray}}$ | $+0.3215\ \text{m}$ | Forward overhang from `base_footprint` center |
| **Tray Service Deck Heights** | $z_{\text{low}}, z_{\text{up}}$ | $0.7812\ \text{m},\ 1.0620\ \text{m}$ | Inner non-slip deck elevations relative to Floor 2 |
| **Navigation Footprint Radius** | $r_{\text{robot}}$ | $0.42\ \text{m}$ | Inflated safety circle for Nav2 costmaps ($0.36\ \text{m}$ physical radius + margin) |

---

## 2. Differential-Drive Kinematics

Because the serving robot uses **two independent coaxial drive wheels** (left and right) supported by passive caster wheels, it is a **non-holonomic** planar system: it cannot slide directly sideways ($v_y \equiv 0$).

### 2.1 Forward Kinematics (Wheel Speeds $\to$ Robot Body Velocity)

Let $v_L$ and $v_R$ ($\text{m/s}$) be the tangential ground velocities of the left and right wheels, driven by wheel angular velocities $\dot{\phi}_L, \dot{\phi}_R$ ($\text{rad/s}$):

$$v_L = R\,\dot{\phi}_L, \qquad v_R = R\,\dot{\phi}_R$$

The robot's forward linear velocity $v_x$ and yaw angular velocity $\omega_z$ in its body frame are:

$$v_x = \frac{v_R + v_L}{2} = \frac{R}{2}(\dot{\phi}_R + \dot{\phi}_L)$$

$$\omega_z = \frac{v_R - v_L}{L} = \frac{R}{L}(\dot{\phi}_R - \dot{\phi}_L)$$

$$\text{Non-Holonomic Constraint:} \qquad v_y = 0$$

### 2.2 Inverse Kinematics (Desired Motion $\to$ Wheel Velocities)

When Nav2 or manual teleoperation publishes `Twist(linear.x = v_x, angular.z = \omega_z)` on `/cmd_vel`, the simulation differential-drive controller computes each wheel's required speed and angular spin:

$$v_R = v_x + \frac{L}{2}\,\omega_z, \qquad v_L = v_x - \frac{L}{2}\,\omega_z$$

$$\dot{\phi}_R = \frac{2\,v_x + L\,\omega_z}{2\,R}, \qquad \dot{\phi}_L = \frac{2\,v_x - L\,\omega_z}{2\,R}$$

**Wheel RPM Synchronization Check (`teleop_keyboard.py`):**  
For equal ground speeds during linear motion vs. in-place rotation, angular speed matches linear speed via:

$$\omega_z = \frac{v_{\text{preset}}}{L/2} = \frac{v_{\text{preset}}}{0.190\ \text{m}}$$

For example, at Crawl speed $v = 0.05\ \text{m/s}$, turning speed is $\omega = 0.05 / 0.190 \approx 0.263\ \text{rad/s}$ so every wheel rotates cleanly at $0.05 / (2\pi \cdot 0.05) \times 60 \approx 9.55\ \text{RPM}$.

### 2.3 Instantaneous Center of Curvature (ICC)

When $v_R \neq v_L$, the robot travels on a circle of signed radius $R_{\text{ICC}}$ perpendicular to the axle:

$$R_{\text{ICC}} = \frac{L}{2} \cdot \frac{v_R + v_L}{v_R - v_L} = \frac{v_x}{\omega_z}$$

- Pure straight travel ($v_R = v_L$): $R_{\text{ICC}} \to \infty$
- Pure zero-radius spin in place ($v_R = -v_L$): $R_{\text{ICC}} = 0$ (critical in narrow hotel aisles!)

### 2.4 Planar Dead-Reckoning Odometry Integration

Over small Gazebo step $\Delta t$ ($\Delta s = v_x \Delta t$, $\Delta\theta = \omega_z \Delta t$), midpoint Runge-Kutta integration updates the robot's pose $(x, y, \psi)$ in the `odom` frame:

$$x_{k+1} = x_k + \Delta s \cos\!\left(\psi_k + \frac{\Delta\theta}{2}\right)$$
$$y_{k+1} = y_k + \Delta s \sin\!\left(\psi_k + \frac{\Delta\theta}{2}\right)$$
$$\psi_{k+1} = \operatorname{wrap}_{[-\pi,\pi]}\!\left(\psi_k + \Delta\theta\right)$$

---

## 3. Rigid-Body Dynamics, Stability & Beverage Spill Prevention

Why does Gazebo acceleration limiting matter for carrying open soup bowls, carafes, and silver cloches?

### 3.1 Rotational & Translational Equations of Motion

Gazebo Harmonic's **DART Physics Engine** solves Newton-Euler dynamics at every tick:

$$F_x = m\,(\dot{v}_x - \omega_z v_y), \qquad \tau_z = I_{zz}\,\dot{\omega}_z$$

With $m = 57.93\ \text{kg}$ and $I_{zz} = 2.16\ \text{kg}\cdot\text{m}^2$, Gazebo clamps wheel accelerations cleanly (`max_linear_acceleration = 1.2 m/s²` in plugin, tightened smoothly by Nav2 DWB to `acc_lim_x = 0.40 m/s²`, `decel_lim_x = -0.45 m/s²`, `acc_lim_theta = 1.4 rad/s²`).

### 3.2 Beverage/Dish Stability Condition on Dual Trays

Consider an unfastened cup or silver cloche resting at elevation $z_{\text{up}} = 1.062\ \text{m}$ under peak deceleration $a_x = 0.45\ \text{m/s}^2$:

- **Lateral / Longitudinal Slosh & Tilt Angle:**  
  $$\theta_{\text{liquid}} = \arctan\!\left(\frac{a_{\text{eff}}}{g}\right) = \arctan\!\left(\frac{0.45}{9.81}\right) \approx 2.63^\circ$$
- **Centrifugal Acceleration During Peak Turn** ($v_x = 0.34\ \text{m/s}$, $\omega_z = 0.90\ \text{rad/s}$):  
  $$a_c = v_x\,\omega_z = 0.34 \times 0.90 = 0.306\ \text{m/s}^2 \implies \mu_{\text{req}} = \frac{a_c}{g} \approx 0.031 \ll \mu_{\text{mat}} (\approx 0.45)$$
- **Whole-Chassis Anti-Tipping Safety Margin** (CoM height $z_{\text{com}} = 0.7665\ \text{m}$, caster base half-length $\approx 0.24\ \text{m}$):  
  $$a_{\text{tip}} = g \cdot \frac{x_{\text{support}}}{z_{\text{com}}} \approx 9.81 \times \frac{0.24}{0.7665} \approx 3.07\ \text{m/s}^2 \gg 0.45\ \text{m/s}^2$$
  The robot operates at **< 15% of its physical tip limit**, ensuring zero spill or chassis pitch bounce!

---

## 4. 3D Rigid-Body Transforms (`SE(3)`), Quaternions & Dual-Tray Pose Lock

### 4.1 Quaternion Yaw Extraction & Composition

Given orientation quaternion $\mathbf{q} = (q_w, q_x, q_y, q_z)$:

$$\psi = \operatorname{atan2}\!\left(2(q_w q_z + q_x q_y),\ 1 - 2(q_y^2 + q_z^2)\right)$$

For multiplying two unit rotations $\mathbf{q}_a \otimes \mathbf{q}_b$:

$$\mathbf{q}_a \otimes \mathbf{q}_b = \begin{bmatrix} w_a w_b - x_a x_b - y_a y_b - z_a z_b \\ w_a x_b + x_a w_b + y_a z_b - z_a y_b \\ w_a y_b - x_a z_b + y_a w_b + z_a x_b \\ w_a z_b + x_a y_b - y_a x_b + z_a w_b \end{bmatrix}$$

### 4.2 50 Hz Atomic Dual-Tray Payload Tracking Math

Every `20 ms` (`50 Hz`), `hotel_food_service_director.py` locks all loaded plates (`ON_TRAY`) onto their designated tray slot $\mathbf{p}_{\text{local}} = (0.3215,\ y_{\text{slot}},\ z_{\text{tray}})$ using exact 3D quaternion rotation (`rotate_vec_by_quat`):

$$\mathbf{p}_{\text{dish, world}}(t) = \mathbf{p}_{\text{robot}}(t) + \mathbf{q}_{\text{robot}}(t) \otimes (0,\ \mathbf{p}_{\text{local}}) \otimes \mathbf{q}_{\text{robot}}^*(t)$$

$$\mathbf{q}_{\text{dish, world}}(t) = \mathbf{q}_{\text{robot}}(t) \otimes \mathbf{q}_{\text{slot}}$$

This keeps multiple dishes rigidly seated with zero relative jitter during turns, stops, and corridor detours.

---

## 5. Sensor Fusion: Extended Kalman Filter (`ekf_filter_node`)

Wheel odometry accumulates heading drift when wheels slip slightly over tiles, while an IMU provides accurate instantaneous angular orientation ($\psi, \dot{\psi}$) but cannot measure $x, y$ directly. `robot_localization` fuses both at **30 Hz** in `two_d_mode: true`:

### State Vector (Planar Reduction of 15-DOF State)
$$\mathbf{x}_k = \begin{bmatrix} x_k & y_k & \psi_k & v_{x,k} & v_{y,k} & \dot{\psi}_k & \ddot{x}_k & \ddot{y}_k \end{bmatrix}^\top$$

### Discrete Prediction Step
$$\hat{\mathbf{x}}_{k|k-1} = f(\hat{\mathbf{x}}_{k-1|k-1}, \Delta t), \qquad \mathbf{P}_{k|k-1} = \mathbf{F}_k \mathbf{P}_{k-1|k-1} \mathbf{F}_k^\top + \mathbf{Q}$$

### Kalman Measurement Update (Wheel Odometry $\mathbf{z}_{\text{odom}} = [v_x, 0, \dot{\psi}]$ + IMU $\mathbf{z}_{\text{imu}} = [\psi, \dot{\psi}]$)
$$\mathbf{K}_k = \mathbf{P}_{k|k-1}\mathbf{H}_k^\top \left(\mathbf{H}_k \mathbf{P}_{k|k-1}\mathbf{H}_k^\top + \mathbf{R}_k\right)^{-1}$$
$$\hat{\mathbf{x}}_{k|k} = \hat{\mathbf{x}}_{k|k-1} + \mathbf{K}_k\left(\mathbf{z}_k - h(\hat{\mathbf{x}}_{k|k-1})\right)$$
$$\mathbf{P}_{k|k} = (\mathbf{I} - \mathbf{K}_k \mathbf{H}_k)\,\mathbf{P}_{k|k-1}$$

Look at the exact trust hierarchy tuned in `src/nammy_bringup/config/ekf.yaml`:
- `odom0`: trusts `vx` ($\sigma^2 = 0.05$), enforces non-holonomic zero sideslip `vy = 0` ($\sigma^2 = 0.005$), blends wheel $\dot{\psi}$ ($\sigma^2 = 0.20$).
- `imu0`: holds **20× stronger heading authority** on IMU $\psi$ and $\dot{\psi}$ ($\sigma^2 = 0.01$ vs `0.20`).
- `smooth_lagged_data: false`: prevents TF tree time-rewind jitter!

---

## 6. SLAM, Occupancy Grids & Yamauchi Frontier Exploration

### 6.1 Polar LiDAR Raycast to 2D World Coordinates

For each of the $720$ laser beams per scan ($\theta_i \in [-\pi, +\pi]$, range $r_i \in [0.12, 12.0]\ \text{m}$):

$$\begin{bmatrix} x_{\text{hit}} \\ y_{\text{hit}} \end{bmatrix} = \begin{bmatrix} x_r \\ y_r \end{bmatrix} + \begin{bmatrix} \cos\psi_r & -\sin\psi_r \\ \sin\psi_r & \cos\psi_r \end{bmatrix} \left(\begin{bmatrix} x_{\text{lidar}} \\ y_{\text{lidar}} \end{bmatrix} + \begin{bmatrix} r_i \cos\theta_i \\ r_i \sin\theta_i \end{bmatrix}\right)$$

### 6.2 Log-Odds Occupancy Grid Updating

Each map cell $m_i$ ($0.050\ \text{m} \times 0.050\ \text{m}$) tracks occupancy probability $p(m_i)$ in log-odds form:

$$l(m_i) = \ln\!\left(\frac{p(m_i)}{1 - p(m_i)}\right), \qquad l_t(m_i) = l_{t-1}(m_i) + l_{\text{sensor}}(m_i, z_t) - l_0$$

Published ROS grid integer values: `-1` (Unknown), `0..24` (Free), `50..100` (Occupied obstacle wall).

### 6.3 Scan-Matching & Ceres Graph Optimization (`slam_toolbox`)

Ceres Solver solves a non-linear least-squares pose graph problem aligning consecutive LiDAR scans ($\min \sum \| \text{Scan}_j \circ T_j - \text{Map} \|^2$) using **Levenberg-Marquardt** trust-region steps (`ceres_linear_solver: SPARSE_NORMAL_CHOLESKY`, `use_scan_barycenter: true`) and closes loops whenever correlation exceeds `0.65` (`loop_closure_search_radius: 6.0 m`).

### 6.4 Autonomous Frontier Clustering & Scoring (`frontier_explorer.py`)

A **frontier cell** is any safe inflated free cell (`< 25`, eroded by `robot_radius_cells`) adjacent via 8-connected neighborhood to an unknown (`-1`) cell.

For each extracted frontier cluster (arc-split whenever size $> 45$ cells into $4\dots 12$ angular sub-clusters so closed rings never collapse onto the robot!), the explorer computes:

$$\Delta\theta = \left|\operatorname{wrap}_{[-\pi,\pi]}\!\left(\operatorname{atan2}(y_f - y_r,\ x_f - x_r) - \psi_r\right)\right|$$

$$\text{HeadingPenalty} = 1.0 + 3.0 \left(\frac{\Delta\theta}{\pi}\right)^2, \qquad \text{DistancePenalty} = 1.0 + 1.2\,d$$

$$\text{Frontier Score} = \frac{2.5 \times N_{\text{cells}}}{\text{DistancePenalty} \times \text{HeadingPenalty}}$$

Look why this converges cleanly: **large forward-facing frontiers** score dramatically higher than distant rear corners, guiding the robot in smooth natural room sweeps until **44 / 44** frontiers complete across `807.0 m²` with zero recoveries.

---

## 7. Localization (AMCL), Costmap Inflation & Nav2 DWB Trajectory Control

### 7.1 Adaptive Monte Carlo Localization (AMCL Particle Filter)

AMCL maintains $N \in [300, 1500]$ pose hypotheses $\mathbf{x}_t^{(i)} = (x_t^{(i)}, y_t^{(i)}, \psi_t^{(i)})$ propagated by differential motion noise and weighted via `likelihood_field` beam scoring (`z_hit=0.85, sigma_hit=0.15 m`):

$$w_t^{(i)} \propto \prod_{k=1}^{M_{\text{beams}}} \left(z_{\text{hit}} \cdot \frac{1}{\sqrt{2\pi\sigma_{\text{hit}}^2}}\exp\!\left(-\frac{d_k^2}{2\sigma_{\text{hit}}^2}\right) + \frac{z_{\text{rand}}}{z_{\max}}\right)$$

### 7.2 Costmap Exponential Inflation Decay

For every grid cell at Euclidean distance $d$ from the nearest obstacle (`robot_radius = 0.42 m`, `inflation_radius = 0.65 m`, `cost_scaling_factor = 5.0`):

$$\text{Cost}(d) = \begin{cases} 254\ (\text{Lethal}) & d = 0 \\ 253\ (\text{Inscribed}) & 0 < d \le r_{\text{robot}} \\ \left\lfloor 252 \cdot \exp\!\left(-5.0\,(d - 0.42)\right) \right\rfloor & 0.42 < d \le 0.65 \\ 0\ (\text{Free}) & d > 0.65 \end{cases}$$

### 7.3 DWB Dynamic Window Local Trajectory Rollout (`15.0 Hz`)

Nav2 samples **`20 × 40 = 800` candidate $(v_x, \omega_z)$ commands** inside the reachable dynamic window $[v - a_{\lim}\Delta t,\ v + a_{\lim}\Delta t]$, simulates each forward `1.7 s`, discards colliding paths, and minimizes:

$$J(v_x, \omega_z) = 32.0\,c_{\text{PathDist}} + 24.0\,c_{\text{PathAlign}} + 24.0\,c_{\text{GoalDist}} + 18.0\,c_{\text{RotateToGoal}} + 16.0\,c_{\text{GoalAlign}} + 0.08\,c_{\text{BaseObstacle}}$$

---

## 8. Closed-Loop Precision Alignment & Anti-Stiction Pulsed Control (`hotel_docking_server.py`)

Nav2 delivers the robot inside `~15–20 cm` of a table or dock; to align cleanly down to **`1.8 – 7.9 cm` and `1.1° – 2.2°`**, `hotel_docking_server.py` switches into a **12 Hz closed-loop P-controller** with hysteresis unlock (`dist_tol = 0.045 m` dock / `0.09 m` table, `yaw_tol = 0.044 rad ≈ 2.52°`):

- **Phase 1 (XY Convergence):**
  - If radial heading error $|\text{steer\_err}| > 0.30\ \text{rad}$: rotates cleanly in place with $\omega_z = \operatorname{clip}(1.6 \cdot \text{steer\_err},\ -0.48,\ +0.48)$ (clamped outside breakaway floor $|\omega_z| \ge 0.22\ \text{rad/s}$).
  - Otherwise drives forward (or short reverse if $d \le 0.25\ \text{m}$ and target behind!) with $v_x = \operatorname{clip}(0.85\,d,\ 0.10,\ 0.16)\ \text{m/s}$ and steering $\omega_z = \operatorname{clip}(1.5 \cdot \text{steer\_err},\ -0.32,\ +0.32)$.
- **Phase 2 (In-Place Clock Heading Alignment & Anti-Stiction Pulses):**
  - If $|e_\psi| > 0.14\ \text{rad}$ ($\sim 8^\circ$): continuous proportional rotation $\omega_z = \operatorname{clip}(1.7\,e_\psi,\ \pm 0.48)$, min `0.22 rad/s`.
  - Below $8^\circ$: fires **2-on / 1-off pulsed torque bursts** at $\pm 0.28\ \text{rad/s}$ (`pulse_step % 3 != 2`) so wheel static friction (stiction) breaks cleanly without overshooting zero!

---

## 9. Multi-Sensor Simulation Mathematics (Vision, Sonar Shield & Virtual Power)

### 9.1 Ultrasonic Directional Cone Projection (`sonar_fusion_node.py`)

Each of the 4 virtual ultrasonic sensors (`front 0°`, `left +30°`, `right -30°`, `rear 180°`, beam $\text{FOV} = 15^\circ = 0.2618\ \text{rad}$) projects $N_{\text{pts}} = 5$ obstacle points $\alpha_k \in [\psi_s - 7.5^\circ,\ \psi_s + 7.5^\circ]$ into `PointCloud2` (`base_link` frame):

$$p_{x,k} = s_x + r \cos\alpha_k, \qquad p_{y,k} = s_y + r \sin\alpha_k, \qquad p_{z,k} = 0.035\ \text{m}$$

Whenever $r < 0.15\ \text{m}$, `nammy/sonar_safety_stop` asserts `True` immediately.

### 9.2 Pinhole Camera Distance Estimation (`sim_hotel_vision_node.py`)

Assuming approximate apparent object height $H_{\text{obj}}$ projected through pinhole vertical focal length $f_y$, estimated range scales inversely with bounding box height $h_{\text{px}}$:

$$d = \frac{f_y \cdot H_{\text{obj}}}{h_{\text{px}}} \approx \frac{K_{\text{class}}}{h_{\text{px}}}$$

Calibrated Gazebo Floor-2 class constants: $K_{\text{guest}} = 210.0$ (triggering proximity alert below `1.15 m`), $K_{\text{dining}} = 145.0$, $K_{\text{cart}} = 175.0$, deduplicated via Intersection-over-Union ($\text{IoU} \le 0.30\dots 0.35$).

### 9.3 Virtual 24V 30Ah Battery Discharge & Charging Model

In `sim_ultrasonic_battery_node.py`, instantaneous current draw $I(t)$ integrates State of Charge ($\text{SoC} \in [0.20, 1.00]$) and terminal voltage $V(t)$:

$$I(t) = \begin{cases} +4.20\ \text{A} & \text{DOCKED and } |v_x| < 0.02\ \text{m/s} \\ -(1.4 + 4.8\,|v_x| + 2.2\,|\omega_z|)\ \text{A} & \text{Active Patrol / Rotation} \end{cases}$$

$$V(t) = 24.4 + 2.8\,\text{SoC}(t) + \Delta V_I, \qquad Q_{\text{Ah}}(t) = 30.0\,\text{SoC}(t)$$

---

## 10. v2 Multi-Floor Extensions: Unified Maps, Panoramic Elevator PID & 3D AR Vision

### 10.1 Unified 5-Floor World-to-Map Rigid Transform (`tools/generate_v2_floor_maps.py`)

All five floor maps (`F1`–`F5`, `720 × 560 px`, $r = 0.050\ \text{m/px}$, origin $(-10.0, -11.0)\ \text{m}$) apply a shared $90^\circ$ planar rotation and translation so every elevator portal registers identically in the ROS `map` frame:

$$m_x = 8.0 - w_y, \qquad m_y = w_x, \qquad \psi_m = \operatorname{wrap}_{[-\pi,\pi]}\!\left(\psi_w - \frac{\pi}{2}\right)$$

$$\text{col} = \left\lfloor \frac{m_x - (-10.0)}{0.050} \right\rfloor, \qquad \text{row} = 559 - \left\lfloor \frac{m_y - (-11.0)}{0.050} \right\rfloor$$

### 10.2 Panoramic Elevator Cabin PID Leveling & Zero-Step Sill Geometry

The cabin prismatic joint (`cabin_lift_joint`, effort limit $40{,}000\ \text{N}$, viscous damping $c = 250.0\ \text{N}\cdot\text{s/m}$) tracks target floor elevations $z^* \in \{0.120, 3.645, 7.125, 10.625, 14.125\}\ \text{m}$ (joint offsets $q^* \in \{-3.525, 0.000, +3.480, +6.980, +10.480\}\ \text{m}$) using Gazebo's continuous PID controller (`Kp = 200000`, `Ki = 150000`, `Kd = 7000`, integral clamp `imax = 10000`):

$$e(t) = q^*(t) - q(t), \qquad F(t) = \operatorname{clip}\!\left(K_p e(t) + K_i \int_0^t e(\tau)\,d\tau + K_d \dot{e}(t),\ -40000,\ +40000\right)$$

- **Velocity Profile:** Trapezoidal/ramped reference at $v_{\text{cab}} = 1.35\ \text{m/s}$ (`~2.6 s` per floor); doors stroke $0.82\ \text{m}$ at $0.90\ \text{m/s}$ (`Kp=450, Ki=20, Kd=80`).
- **Leveling Settle Criterion (`v2_elevator_controller.py`):** $|q - q^*| \le 2.5\ \text{mm}$ held across 3 consecutive ticks (`10.0 s` bounded fallback: $|q - q^*| \le 5.0\ \text{mm}$ with $q \ge q^* - 2.0\ \text{mm}$, preventing negative lip snags across the `2 mm` cab-to-sill seam).

### 10.3 Z-Aware 50 Hz Dual-Tray Tracking Inside a Moving Elevator

In v2, dish elevation $z_{\text{robot}}(t)$ is no longer fixed to Floor 2—it tracks the live 3D pose $\mathbf{p}_r(t) = [x_r, y_r, z_r]^\top$ at `50 Hz`:

$$\mathbf{p}_{\text{dish}}(t) = \begin{bmatrix} x_r(t) \\ y_r(t) \\ z_r(t) \end{bmatrix} + R(\mathbf{q}_r(t))\begin{bmatrix} 0.3215 \\ y_{\text{slot}} \\ z_{\text{low/up}} \end{bmatrix}, \qquad z_{\text{low}} = 0.7812\ \text{m},\ z_{\text{up}} = 1.0620\ \text{m}$$

### 10.4 3D Pinhole Back-Projection for RViz2 AR Camera Frustum (`sim_hotel_vision_node.py`)

Using live intrinsics $(f_x, f_y, c_x, c_y)$ from `/camera/camera_info`, pixel coordinates $(u, v)$ and estimated metric depth $Z$ project directly into `camera_optical_frame` for `/vision/projected_markers`, `/vision/projected_points`, and `/vision/projected_image_cloud`:

$$X_c = \frac{(u - c_x)\,Z}{f_x}, \qquad Y_c = \frac{(v - c_y)\,Z}{f_y}, \qquad Z_c = Z$$

---

*Copyright (c) 2026 Naman Harshwal. All Rights Reserved. | Hardware & Design Engineer / Roboroid Owner: Rajkumar Rao.*

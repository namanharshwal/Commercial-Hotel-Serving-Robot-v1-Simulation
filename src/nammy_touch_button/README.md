<!--
  Commercial Hotel Serving Robot v1 — Autonomous Gazebo & ROS 2 Simulation
  Copyright (c) 2026 Naman Harshwal. All Rights Reserved.
  Lead Robotics, Software & Simulation Developer : Naman Harshwal <namanharshwal@gmail.com>
  Hardware, Mechanical Design & Roboroid Owner   : Rajkumar Rao
  License: Proprietary — All Rights Reserved (see LICENSE)
-->

<div align="center">

[← Root README](../../README.md) · [Architecture](../../docs/ARCHITECTURE.md) · [Hotel Workflows](../../docs/HOTEL_SERVICE_WORKFLOWS.md) · [Real vs. Simulation](../../docs/REAL_VS_SIMULATION.md)

</div>

---

# `nammy_touch_button` — Guest Delivery Confirmation & Touch HRI

| Package Metadata | Specification |
| :--- | :--- |
| **ROS 2 Package** | `nammy_touch_button` |
| **Build Type** | `ament_python` |
| **Subsystem Layer** | Human-Robot Interaction — Tap vs. Long-Press Confirmation State Machine |
| **Primary Node** | `touch_button_node` (`20.0 Hz` hold timer, `long_press_sec = 1.5 s`) |
| **Primary Launch** | `ros2 launch nammy_touch_button touch_button.launch.py` |

---

## 1. Plain-English Overview & Hospitality Role

After Nammy parks safely beside a guest table with hot dishes, the robot waits politely for human confirmation before driving away. **`nammy_touch_button`** handles that interactive handshake cleanly: distinguishing quick confirmatory taps from sustained long-press holds (`≥ 1.5 s`), triggering polite chime & LED celebration feedback, and dispatching confirmation events back to `hotel_food_service_director.py`.

---

## 2. Tap & Hold State Machine Flow

```mermaid
flowchart LR
    RAW["nammy/touch_button/raw (Bool)"] --> FSM{"20 Hz Debounce & Hold Check (1.5 s)"}
    FSM -->|"Release < 1.5 s"| TAP["Event: TAP -> Mode Dispatcher"]
    FSM -->|"Hold >= 1.5 s"| HOLD["Event: LONG_PRESS -> Mode Dispatcher"]
    TAP --> OUT["hotel_service/touch_event + audio + LED + door/estop"]
    HOLD --> OUT
```

---

## 3. Real Physical Robot vs. Simulation Equivalence

| Aspect | Real Physical Serving Robot | Simulation (`nammy_touch_button`) |
| :--- | :--- | :--- |
| **Touch Sensor** | Capacitive or tactile confirmation button on head/torso | Synthetic pulses injected onto `nammy/touch_button/raw` during guest table waits |
| **HRI Logic** | Exact same ROS 2 `touch_button_node` state machine | Identical multi-mode behavior (`DELIVERY_ACKNOWLEDGE`, `SERVICE_CALL`, `DOOR_RELEASE`, `EMERGENCY_STOP`) |

---

## 4. Operating Modes & Temporal Condition Logic (`touch_button_node.py`)

At `20.0 Hz` ($\Delta t = 0.05\ \text{s}$), hold duration $\Delta T_{\text{hold}} = t_{\text{now}} - t_{\text{press}}$ classifies gestures cleanly:

$$\text{Gesture} = \begin{cases} \text{LONG\_PRESS}, & \text{if } \text{pressed} \land \Delta T_{\text{hold}} \ge 1.5\ \text{s} \\ \text{TAP}, & \text{if released cleanly with } \Delta T_{\text{hold}} < 1.5\ \text{s} \end{cases}$$

| `mode` Parameter | Published Action | Audio / LED Response |
| :--- | :--- | :--- |
| **`DELIVERY_ACKNOWLEDGE`** *(Default)* | `DELIVERY_CONFIRMED` on `hotel_service/touch_event` | `arrival` chime + Rainbow celebration (`mode=3`) |
| **`SERVICE_CALL`** | `GUEST_TOUCH_TAP` / `LONG_PRESS` | `greeting` / `chime` + Pink breathe or Sparkle |
| **`DOOR_RELEASE`** | `True` on `nammy/door/release` | `chime` + Solid emerald green unlock glow |
| **`EMERGENCY_STOP`** | `True` on `emergency_stop` | `estop` alarm + High-rate crimson strobe (`100 ms`) |

---

## 5. Package Structure & Testing Helpers

| File | Description |
| :--- | :--- |
| `nammy_touch_button/touch_button_node.py` | Tap/long-press gesture state machine & multi-mode action dispatcher |
| `launch/touch_button.launch.py` | Starts node with configurable `mode`, `long_press_sec`, `auto_audio_feedback`, `auto_led_feedback` |
| `scripts/test_touch_button.py` | Standalone pulse test utility simulating tap & hold triggers |

---

## 6. Build, Launch & Verification Commands

```bash
# Launch touch button handler in showcase delivery confirmation mode
ros2 launch nammy_touch_button touch_button.launch.py mode:=DELIVERY_ACKNOWLEDGE

# Send simulated guest tap & hold sequence
ros2 run nammy_touch_button test_touch_button.py
```

---

<div align="center">

**Copyright © 2026 Naman Harshwal. All Rights Reserved.**  
*Software, Autonomy & Simulation Developer: **Naman Harshwal*** · *Hardware, Design Engineer & Owner of Roboroid: **Rajkumar Rao***

</div>

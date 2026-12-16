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

# `nammy_led` — Expressive RGB Hospitality State Signaling

| Package Metadata | Specification |
| :--- | :--- |
| **ROS 2 Package** | `nammy_led` |
| **Build Type** | `ament_python` |
| **Subsystem Layer** | Human-Robot Interaction — Optical Chassis Signaling State Machine |
| **Primary Node** | `led_controller_node` (`direct_serial:=False`) |
| **Primary Launch** | `ros2 launch nammy_led led.launch.py` |

---

## 1. Plain-English Overview & Hospitality Role

Just as vehicle brake lights and turn indicators communicate intent instantaneously, **`nammy_led`** gives guests and hotel staff immediate visual awareness: cyan breathing while gliding smoothly across dining lanes, warm pink when engaging a guest, rainbow spectrum celebration upon meal arrival, emerald pulses while charging on dock, amber alert during obstacle yields, and red blink on Emergency Stop.

---

## 2. State-to-Optical Mapping Flow

```mermaid
flowchart LR
    IN["/hotel_service/status + /emergency_stop + battery_state + guest_proximity_alert"] --> LED["led_controller_node (17 Presets)"]
    LED -->|"[R, G, B, Mode, Period_L, Period_H]"| RAW["nammy/led/command_raw (UInt8MultiArray)"]
    LED -->|"Human-Readable State"| LOG["nammy/led/status (String)"]
```

---

## 3. Real Physical Robot vs. Simulation Equivalence

| Aspect | Real Physical Serving Robot | Simulation (`nammy_led`) |
| :--- | :--- | :--- |
| **Physical Driver** | Perimeter addressable LED strip & visor illuminators | Pure-software ROS 2 publisher (`direct_serial:=false`, zero hardware I/O) |
| **Packet Encoding** | Compact 6-byte binary command frame | Exact same `[R, G, B, Mode, Period_LSB, Period_MSB]` `UInt8MultiArray` contract |

---

## 4. Calibrated Presets & Bit Encoding (`led_controller_node.py`)

$$\text{Period}_{\text{LSB}} = P \bmod 256, \qquad \text{Period}_{\text{MSB}} = \left\lfloor \frac{P}{256} \right\rfloor \bmod 256, \qquad \mathbf{u} = [R, G, B, \text{Mode}, \text{Period}_{\text{LSB}}, \text{Period}_{\text{MSB}}]$$

| Preset Key | RGB Color | Mode | Period `(ms)` | Hospitality / Safety Context |
| :--- | :---: | :---: | :---: | :--- |
| `STANDBY` / `TRANSIT` | `(0, 180/220, 255)` | Breathe (`1`) | `2200` / `1000` | Awake idle or cruising between tables |
| `DELIVERY_COMPLETE` | Spectrum `(0, 0, 0)` | Rainbow (`3`) | `2000` | Plated meal arrived at guest table |
| `GUEST_INTERACTION` | Pink `(255, 80, 180)` | Solid (`0`) | `1000` | Guest proximity or touch acknowledgment |
| `OBSTACLE_WAIT` | Amber `(255, 180, 0)` | Breathe (`1`) | `1200` | Yielding courteously for luggage cart or diner |
| `DOCKING` / `CHARGING` | Cobalt / Emerald | Breathe (`1`) | `1200` / `1800` | Auto-dock lock & active smart charging |
| `LOW_BATTERY` / `ESTOP` | Orange / Red | Blink (`2`) | `500` / `250` | Low charge `< 20%` or safety interlock |

---

## 5. Package Structure & ROS 2 Interfaces

| File / Topic | Type / Role | Description |
| :--- | :---: | :--- |
| `nammy_led/led_controller_node.py` | Console Node | Translates telemetry states into optical packets (`direct_serial:=false`) |
| `launch/led.launch.py` | Launch File | Starts LED signaling node (`default_preset:=STANDBY`, `enable_state_lighting:=True`) |
| `nammy/led/command` / `color` / `raw` | Subscribed | Manual preset string, `ColorRGBA`, or direct 6-byte override |
| `nammy/led/command_raw` / `status` | Published | Raw optical command array & human-readable status label |

---

## 6. Build, Launch & Verification Commands

```bash
# Trigger celebratory arrival lighting manually in simulation
ros2 topic pub --once /nammy/led/command std_msgs/msg/String "{data: 'DELIVERY_COMPLETE'}"
```

---

<div align="center">

**Copyright © 2026 Naman Harshwal. All Rights Reserved.**  
*Software, Autonomy & Simulation Developer: **Naman Harshwal*** · *Hardware, Design Engineer & Owner of Roboroid: **Rajkumar Rao***

</div>

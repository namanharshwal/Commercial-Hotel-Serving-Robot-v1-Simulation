<!--
  Commercial Hotel Serving Robot v1 — Autonomous Gazebo & ROS 2 Simulation
  Copyright (c) 2026 Naman Harshwal. All Rights Reserved.
  Lead Robotics, Software & Simulation Developer : Naman Harshwal <namanharshwal@gmail.com>
  Hardware, Mechanical Design & Roboroid Owner   : Rajkumar Rao
  License: Proprietary — All Rights Reserved (see LICENSE)
-->

# `nammy_led` — Expressive RGB Chassis Underglow & Hospitality State Signaling

> **Plain-English Summary (For Zero Robotics Background):**  
> In a busy dining hall, guests and hotel waitstaff should understand what the robot is doing at a single glance—just like brake lights and turn signals on a car. **`nammy_led`** controls Nammy's perimeter RGB lighting presets: calm cyan-blue breathing when cruising tables, glowing hospitality pink when greeting a guest, celebratory rainbow chime upon meal arrival, soft green pulses while wireless-charging on its dock, amber warning if an aisle is blocked, and rapid red flash if Emergency Stop activates.

---

## 1. Hotel Service Role & Automatic Visual Language

`LedControllerNode` listens automatically to `/hotel_service/status`, `/emergency_stop`, `nammy/battery_state`, and `/vision/guest_proximity_alert`, translating abstract robot states into intuitive hospitality light packets (`UInt8MultiArray`: `[R, G, B, Mode, Period_L, Period_H]` + human-readable status strings on `nammy/led/status`).

### 1.1 Built-in Lighting Presets (`COLOR_PRESETS`)
| Service State / Preset | Color `(R, G, B)` | Animation Mode | Period `(ms)` | Meaning for Guests & Hotel Staff |
|---|---|---|---|---|
| `STANDBY` | Cyan `(0, 180, 255)` | Breathe (`1`) | `2200` | Awake & idle, ready for dispatch |
| `TRANSIT` / `NAVIGATING` | Neon Cyan `(0, 220, 255)` | Breathe (`1`) | `1000` | Gliding smoothly toward dining table or kitchen |
| `TURNING` | Amber `(255, 160, 0)` | Blink (`2`) | `400` | Rotating in tight dining aisles |
| `REVERSING` | White `(255, 255, 255)` | Blink (`2`) | `600` | Backing away from dock or table stall |
| `OBSTACLE_WAIT` | Warm Amber `(255, 180, 0)` | Breathe (`1`) | `1200` | Yielding politely for guest or luggage cart |
| `DELIVERY_COMPLETE` | Spectrum `(0, 0, 0)` | Rainbow (`3`) | `2000` | Food arrived safely — please unload indicated tray! |
| `GUEST_INTERACTION` | Pink `(255, 80, 180)` | Solid (`0`) | `1000` | Touch panel active / guest acknowledgment |
| `DOCKING` | Cobalt `(0, 140, 255)` | Breathe (`1`) | `1200` | Precision parking alignment (`12 Hz` lock-in) |
| `CHARGING` | Emerald `(0, 255, 60)` | Breathe (`1`) | `1800` | Docked & absorbing `+4.20 A` smart charge |
| `CHARGED_FULL` | Green `(0, 255, 50)` | Solid (`0`) | `1000` | Battery full (`100%`) |
| `LOW_BATTERY` | Orange `(255, 140, 0)` | Blink (`2`) | `500` | State of charge `< 20%`, heading to dock soon |
| `CRITICAL_BATTERY` / `ESTOP` | Crimson Red `(255, 0, 0)` | Alert/Blink (`4`/`2`) | `350`/`250` | Immediate attention / safety interlock engaged |
| `MAPPING` / `TELEOP` | Royal Blue / Purple | Breathe (`1`) | `1200` | Mapping hotel floor / Engineer manual drive |

---

## 2. State-Machine Mapping & Real vs. Simulation

| Aspect | Real Physical Serving Robot | Simulation (`nammy_led`) |
|---|---|---|
| **Physical Actuation** | Addressable RGB strip controller integrated around base skirt & visor | Pure software ROS 2 signaling (`direct_serial:=false`) with zero hardware I/O dependencies |
| **Protocol Encoding** | Compact 6-byte optical command frame (`[R, G, B, Mode, Period_LSB, Period_MSB]`) | Identical `UInt8MultiArray` packet format published on `nammy/led/command_raw` + logs on `nammy/led/status` |

```text
period_lsb = period_ms & 0xFF
period_msb = (period_ms >> 8) & 0xFF
payload    = [R, G, B, Mode ∈ {0..5}, period_lsb, period_msb]
```

---

## 3. Package Files & Topics (`src/nammy_led`)

| File | Description |
|---|---|
| `nammy_led/led_controller_node.py` | Pure-simulation ROS 2 RGB signaling controller with automatic hotel-state subscription mapping |
| `launch/led.launch.py` | Launches `led_controller_node` cleanly with configurable `default_preset` and `enable_state_lighting` |

```bash
# Test triggering a Rainbow celebration lighting state manually
ros2 topic pub --once /nammy/led/command std_msgs/msg/String "{data: 'DELIVERY_COMPLETE'}"
```

---

<div align="center">

**Copyright © 2026 Naman Harshwal. All Rights Reserved.**  
*Software, Autonomy & Simulation Developer: **Naman Harshwal*** · *Hardware, Design Engineer & Owner of Roboroid: **Rajkumar Rao***

</div>

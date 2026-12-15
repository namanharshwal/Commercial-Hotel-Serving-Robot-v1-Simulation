<!--
  Commercial Hotel Serving Robot v1 — Autonomous Gazebo & ROS 2 Simulation
  Copyright (c) 2026 Naman Harshwal. All Rights Reserved.
  Lead Robotics, Software & Simulation Developer : Naman Harshwal <namanharshwal@gmail.com>
  Hardware, Mechanical Design & Roboroid Owner   : Rajkumar Rao
  License: Proprietary — All Rights Reserved (see LICENSE)
-->

# `nammy_touch_button` — Guest Delivery Confirmation & Capacitive Touch HRI

> **Plain-English Summary (For Zero Robotics Background):**  
> When Nammy reaches Table 4 with your meal, how does the robot know when you have lifted your tray and are ready for it to leave? On a physical robot, a glowing touch button on top lets the guest tap *"Thank you / Complete"*. **`nammy_touch_button`** implements that complete human-robot interaction brain: distinguishing quick taps from held long-presses (`≥ 1.5 s`), ringing a polite chime (`nammy_audio`), updating lighting (`nammy_led`), and telling the Food Service Director to unlock the robot for its next table!

---

## 1. Hotel Service Role & Multi-Mode Behavior

Depending on deployment configuration (`mode` parameter), a single tap or long press dispatches different hospitality workflows:

| Mode | Triggered Behavior in Hotel Service |
|---|---|
| **`DELIVERY_ACKNOWLEDGE`** *(Showcase Default)* | Publishes `DELIVERY_CONFIRMED` to `hotel_service/touch_event`, triggers `arrival` chime + celebratory rainbow lighting |
| **`SERVICE_CALL`** | Publishes `GUEST_TOUCH_TAP` (triggers greeting chime + hospitality pink) or `GUEST_TOUCH_LONG_PRESS` (chime + sparkle) |
| **`DOOR_RELEASE`** | Publishes `True` on `nammy/door/release` with green unlock confirmation for secured compartment builds |
| **`EMERGENCY_STOP`** | Latches `True` onto `emergency_stop` with urgent red alert strobe & audio warning |

---

## 2. Tap vs. Long-Press State Machine & Debounce Logic (`touch_button_node.py`)

A periodic `20 Hz` (`0.05 s`) timer measures hold duration `(t_now - t_press)` cleanly against `long_press_sec = 1.5 s`:

```text
[IDLE (is_pressed=False)]
   │  (raw_touch == True)
   ▼
[PRESSED] ──► Immediate feedback: sound="touch_confirm", pink breathe LED, state=True
   ├── Held ≥ 1.5s while still down ──► emits "LONG_PRESS" immediately & latches long_press_triggered=True
   └── Released before 1.5s         ──► emits "RELEASED" then "TAP" -> executes Mode Action!
```

---

## 3. Real Robot vs. Simulation Equivalence

| Aspect | Real Physical Serving Robot | Simulation (`nammy_touch_button`) |
|---|---|---|
| **Input Source** | Physical capacitive/tactile guest button reading finger capacitance changes | Simulation events published onto `nammy/touch_button/raw` (`std_msgs/Bool`) by `hotel_food_service_director.py` or test scripts |
| **State & HRI Logic** | Exact same ROS 2 `TouchButtonNode` state machine, debouncer, and multi-mode dispatcher | Same executable (`touch_button_node`) wired to audio, LED & hotel director topics |

---

## 4. Package Files & Testing (`src/nammy_touch_button`)

| File | Description |
|---|---|
| `nammy_touch_button/touch_button_node.py` | Tap / long-press detector & multi-mode hospitality coordinator |
| `launch/touch_button.launch.py` | Launches touch button node with configurable `mode` & `long_press_sec` |
| `scripts/test_touch_button.py` | Interactive/automated simulation helper publishing synthetic tap & hold pulses |

```bash
# Run the automated touch-button simulation node
ros2 launch nammy_touch_button touch_button.launch.py mode:=DELIVERY_ACKNOWLEDGE

# Simulate a guest pressing and tapping the button cleanly
ros2 run nammy_touch_button test_touch_button.py
```

---

<div align="center">

**Copyright © 2026 Naman Harshwal. All Rights Reserved.**  
*Software, Autonomy & Simulation Developer: **Naman Harshwal*** · *Hardware, Design Engineer & Owner of Roboroid: **Rajkumar Rao***

</div>

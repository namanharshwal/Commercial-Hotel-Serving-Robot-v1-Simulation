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

# `nammy_audio` — Hospitality Voice Cues, Chimes & Non-Blocking Audio

| Package Metadata | Specification |
| :--- | :--- |
| **ROS 2 Package** | `nammy_audio` |
| **Build Type** | `ament_python` |
| **Subsystem Layer** | Human-Robot Interaction — Acoustic Chimes & Spoken Hospitality Cues |
| **Primary Node** | `audio_player_node` (`default_volume = 0.85`, async thread worker) |
| **Sound Library** | `8` bundled `.wav` hospitality cues (`sounds/*.wav`) |

---

## 1. Plain-English Overview & Hospitality Role

Pleasant sound design signals hospitality presence without startling guests. **`nammy_audio`** triggers gentle melodic chimes when Nammy arrives at dining tables, confirms guest touch taps, yields politely behind corridor luggage carts, and announces shift status updates in background threads so wheel control never blocks.

---

## 2. Asynchronous Audio Pipeline

```mermaid
flowchart LR
    TRG["nammy/audio/{play,speak,volume} + touch_button/event + emergency_stop"] --> NODE["audio_player_node"]
    NODE -->|"Daemon Thread (non-blocking)"| OUT["Desktop Audio (paplay / aplay) + TTS Logger"]
    NODE -->|"'PLAYED:<cue>' / 'SPOKE:<text>'"| STAT["nammy/audio/status"]
```

---

## 3. Real Physical Robot vs. Simulation Equivalence

| Component | Real Physical Serving Robot | Simulation (`nammy_audio`) |
| :--- | :--- | :--- |
| **Playback Device** | Embedded speaker amplifier inside upper torso housing | Standard Ubuntu 24.04 desktop audio (`paplay` / `aplay`) + ROS console TTS output |
| **Topic Interface** | Identical `/nammy/audio/{play,speak,volume}` subscriptions | Exact same node logic, `0.0 – 1.0` volume clamp & `.wav` cue suite |

---

## 4. Bundled Acoustic Hospitality Cue Library (`sounds/`)

| `.wav` File | Volume Scaling Relation | Hospitality Trigger Context |
| :--- | :---: | :--- |
| `ready.wav` | `pa_vol = int(clamp(V, 0, 1) * 65536)` | Autonomy stack initialized & docked standby |
| `greeting.wav` | 16-bit PCM desktop mix | Polite guest encounter greeting |
| `chime.wav` | 16-bit PCM desktop mix | Gentle pre-departure notification / long press |
| `arrival.wav` | 16-bit PCM desktop mix | Table 1–6 arrival or `DELIVERY_CONFIRMED` |
| `touch_confirm.wav` | 16-bit PCM desktop mix | Instant feedback on `nammy/touch_button/event == TAP` |
| `obstacle.wav` | 16-bit PCM desktop mix | Courteous pause behind blocked aisles / luggage cart |
| `warning.wav` | 16-bit PCM desktop mix | Low battery or operator attention notice |
| `estop.wav` | 16-bit PCM desktop mix | Distinct emergency stop activation alert |

---

## 5. Package Structure & ROS 2 Interfaces

| File | Responsibility |
| :--- | :--- |
| `nammy_audio/audio_player_node.py` | Multi-threaded non-blocking `.wav` chime & concierge TTS logger node |
| `nammy_audio/sound_generator.py` | Procedural harmonic synthesis helper for regenerating `.wav` assets |
| `launch/audio.launch.py` | Starts `audio_player_node` (`default_volume:=0.85`, `enable_tts:=True`) |
| `scripts/test_audio.py` | Utility cycling test chimes cleanly across desktop audio |

---

## 6. Build, Launch & Verification Commands

```bash
# Play table arrival chime over desktop audio cleanly
ros2 topic pub --once /nammy/audio/play std_msgs/msg/String "{data: 'arrival'}"
```

---

<div align="center">

**Copyright © 2026 Naman Harshwal. All Rights Reserved.**  
*Software, Autonomy & Simulation Developer: **Naman Harshwal*** · *Hardware, Design Engineer & Owner of Roboroid: **Rajkumar Rao***

</div>

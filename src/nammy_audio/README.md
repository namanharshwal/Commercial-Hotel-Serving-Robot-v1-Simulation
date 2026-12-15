<!--
  Commercial Hotel Serving Robot v1 — Autonomous Gazebo & ROS 2 Simulation
  Copyright (c) 2026 Naman Harshwal. All Rights Reserved.
  Lead Robotics, Software & Simulation Developer : Naman Harshwal <namanharshwal@gmail.com>
  Hardware, Mechanical Design & Roboroid Owner   : Rajkumar Rao
  License: Proprietary — All Rights Reserved (see LICENSE)
-->

# `nammy_audio` — Hospitality Voice Cues, Chimes & Non-Blocking Audio

> **Plain-English Summary (For Zero Robotics Background):**  
> Just like pleasant elevator chimes or a polite *"Excuse me, your gourmet dinner has arrived at Table 1"* in a luxury resort, **`nammy_audio`** gives Nammy its voice and crisp sound library. Whenever Nammy arrives at a table, confirms a guest touch tap, warns about a blocked aisle, or needs an emergency stop, this package plays crisp synthesized `.wav` chimes and logs spoken announcements without ever freezing robot movement.

---

## 1. Hotel Service Sound Library (`sounds/`)

All 8 acoustic hospitality cues are packaged locally (and can be regenerated via `sound_generator.py`):

| WAV Cue | Trigger Condition | Purpose in Dining Service |
|---|---|---|
| `ready.wav` | System startup complete | Confirms navigation, sensors & trays are operational |
| `greeting.wav` | Guest detected / Service tap | Warm hospitality chime when engaging a guest |
| `chime.wav` | Soft notification / Long press | Gentle courtesy alert before backing or leaving dock |
| `arrival.wav` | Reached Table 1–6 / Dock | Announces tray readiness at destination table |
| `touch_confirm.wav` | `nammy/touch_button/event == "TAP"` | Tactile confirmation bell when guest taps button |
| `obstacle.wav` | Blocked aisle / Cart pause | Polite alert asking corridor traffic for room |
| `warning.wav` | Caution / Low battery | Operator notification for attention needed |
| `estop.wav` | `/emergency_stop == True` | Distinct immediate safety stop alert |

---

## 2. Asynchronous Architecture (`audio_player_node.py`)

To guarantee audio playback never stalls a navigation or safety callback thread:
- `_on_play` spawns a daemon worker thread invoking non-blocking `paplay` (PulseAudio/PipeWire scaled accurately to `[0.0 .. 1.0] * 65536` volume) or fallback `aplay`.
- `_on_speak` prints clean `[SIM TTS]` concierge scripts (`"Good evening! Your Steak Feast has arrived on the upper tray..."`) and confirms completion on `nammy/audio/status`.

---

## 3. Real Robot vs. Simulation Equivalence

| Component | Real Physical Serving Robot | Simulation (`nammy_audio`) |
|---|---|---|
| **Audio Output** | Integrated chest amplifier & stereo lobby speakers | Standard Ubuntu 24.04 desktop `paplay` / `aplay` audio backend + structured TTS logs |
| **Trigger Logic** | Subscribes to `nammy/audio/play`, `nammy/audio/speak`, `/emergency_stop`, & touch events | Exact same ROS 2 topic contract & `.wav` cue suite |

---

## 4. Package Files & Testing (`src/nammy_audio`)

| File | Description |
|---|---|
| `nammy_audio/audio_player_node.py` | Multi-threaded non-blocking `.wav` chime & concierge TTS announcement node |
| `nammy_audio/sound_generator.py` | Procedural audio synthesis helper for regenerating crisp harmonic `.wav` chimes |
| `launch/audio.launch.py` | Starts `audio_player_node` with configurable `default_volume` (`0.85`) |
| `scripts/test_audio.py` | Quick utility cycling through hospitality audio cues |

```bash
# Play a test hospitality arrival chime
ros2 topic pub --once /nammy/audio/play std_msgs/msg/String "{data: 'arrival'}"
```

---

<div align="center">

**Copyright © 2026 Naman Harshwal. All Rights Reserved.**  
*Software, Autonomy & Simulation Developer: **Naman Harshwal*** · *Hardware, Design Engineer & Owner of Roboroid: **Rajkumar Rao***

</div>

#!/usr/bin/env python3
# Commercial Hotel Serving Robot v1 — Autonomous Gazebo & ROS 2 Simulation
# Copyright (c) 2026 Naman Harshwal. All Rights Reserved.
# Lead Robotics, Software & Simulation Developer : Naman Harshwal <namanharshwal@gmail.com>
# Hardware, Mechanical Design & Roboroid Owner   : Rajkumar Rao
# License: Proprietary — All Rights Reserved (see LICENSE)
"""
==============================================================================
sound_generator.py - Procedural High-Fidelity Audio Synthesizer
Generates clean, studio-grade 16-bit 44.1kHz WAV sound assets for Nammy Robot.

Maintainer: Naman Harshwal <namanharshwal@gmail.com>
Copyright (c) 2026 Roboroid. All rights reserved.
==============================================================================
"""

import os
import wave
import math
import struct

def generate_wav(file_path: str, samples, sample_rate: int = 44100):
    os.makedirs(os.path.dirname(os.path.abspath(file_path)), exist_ok=True)
    with wave.open(file_path, 'w') as wav:
        wav.setnchannels(1)  # Mono
        wav.setsampwidth(2)  # 16-bit PCM
        wav.setframerate(sample_rate)
        raw_bytes = bytearray()
        for s in samples:
            val = int(max(-32767, min(32767, s * 30000)))
            raw_bytes.extend(struct.pack('<h', val))
        wav.writeframes(raw_bytes)

def make_chime(output_path: str):
    """Modern two-tone hospitality chime (C6 + G6)."""
    rate = 44100
    duration = 1.2
    n = int(rate * duration)
    samples = []
    for i in range(n):
        t = i / rate
        env = math.exp(-3.2 * t)
        s = 0.65 * math.sin(2 * math.pi * 1046.50 * t) + 0.35 * math.sin(2 * math.pi * 1567.98 * t)
        samples.append(s * env)
    generate_wav(output_path, samples, rate)

def make_greeting(output_path: str):
    """Warm 3-tone welcoming arpeggio (C5 -> E5 -> G5)."""
    rate = 44100
    tones = [(523.25, 0.22), (659.25, 0.22), (783.99, 0.60)]
    samples = []
    for freq, dur in tones:
        n = int(rate * dur)
        for i in range(n):
            t = i / rate
            env = math.sin(math.pi * min(1.0, t / dur)) * math.exp(-2.0 * t)
            s = 0.8 * math.sin(2 * math.pi * freq * t) + 0.2 * math.sin(4 * math.pi * freq * t)
            samples.append(s * env)
    generate_wav(output_path, samples, rate)

def make_arrival(output_path: str):
    """4-tone mission accomplished celebration chime (C5 -> E5 -> G5 -> C6)."""
    rate = 44100
    tones = [(523.25, 0.18), (659.25, 0.18), (783.99, 0.18), (1046.50, 0.80)]
    samples = []
    for freq, dur in tones:
        n = int(rate * dur)
        for i in range(n):
            t = i / rate
            env = math.sin(math.pi * min(1.0, t / dur)) * math.exp(-2.5 * t)
            s = 0.75 * math.sin(2 * math.pi * freq * t) + 0.25 * math.sin(4 * math.pi * freq * t)
            samples.append(s * env)
    generate_wav(output_path, samples, rate)

def make_touch_confirm(output_path: str):
    """Crisp modern haptic click / touch confirmation beep."""
    rate = 44100
    duration = 0.08
    n = int(rate * duration)
    samples = []
    for i in range(n):
        t = i / rate
        env = math.exp(-25.0 * t)
        freq = 880.0 + (1760.0 - 880.0) * (t / duration)
        s = math.sin(2 * math.pi * freq * t)
        samples.append(s * env)
    generate_wav(output_path, samples, rate)

def make_obstacle(output_path: str):
    """Polite double soft pulse (A4 -> C5)."""
    rate = 44100
    samples = []
    # Beep 1
    n1 = int(rate * 0.12)
    for i in range(n1):
        t = i / rate
        env = math.sin(math.pi * (t / 0.12))
        samples.append(0.6 * math.sin(2 * math.pi * 440.0 * t) * env)
    # Pause
    samples.extend([0.0] * int(rate * 0.08))
    # Beep 2
    n2 = int(rate * 0.15)
    for i in range(n2):
        t = i / rate
        env = math.sin(math.pi * (t / 0.15))
        samples.append(0.7 * math.sin(2 * math.pi * 554.37 * t) * env)
    generate_wav(output_path, samples, rate)

def make_warning(output_path: str):
    """Industrial caution warble."""
    rate = 44100
    duration = 0.8
    n = int(rate * duration)
    samples = []
    for i in range(n):
        t = i / rate
        # 6 Hz warble between 600 Hz and 900 Hz
        freq = 750.0 + 150.0 * math.sin(2 * math.pi * 6.0 * t)
        env = 0.8 * (1.0 - (t / duration) * 0.3)
        s = math.sin(2 * math.pi * freq * t)
        samples.append(s * env)
    generate_wav(output_path, samples, rate)

def make_estop(output_path: str):
    """Urgent safety klaxon siren."""
    rate = 44100
    duration = 0.9
    n = int(rate * duration)
    samples = []
    for i in range(n):
        t = i / rate
        # Fast descending pitch
        cycle_t = t % 0.3
        freq = 1200.0 - (cycle_t / 0.3) * 600.0
        s = 0.85 * math.sin(2 * math.pi * freq * t)
        samples.append(s)
    generate_wav(output_path, samples, rate)

def make_ready(output_path: str):
    """Roboroid system online boot sound."""
    rate = 44100
    tones = [(440.0, 0.12), (554.37, 0.12), (659.25, 0.15), (880.0, 0.50)]
    samples = []
    for freq, dur in tones:
        n = int(rate * dur)
        for i in range(n):
            t = i / rate
            env = math.sin(math.pi * min(1.0, t / dur)) * math.exp(-2.2 * t)
            s = 0.8 * math.sin(2 * math.pi * freq * t)
            samples.append(s * env)
    generate_wav(output_path, samples, rate)

def generate_all_sounds(sound_dir: str):
    os.makedirs(sound_dir, exist_ok=True)
    sound_map = {
        'chime.wav': make_chime,
        'greeting.wav': make_greeting,
        'arrival.wav': make_arrival,
        'touch_confirm.wav': make_touch_confirm,
        'obstacle.wav': make_obstacle,
        'warning.wav': make_warning,
        'estop.wav': make_estop,
        'ready.wav': make_ready,
    }
    for fname, func in sound_map.items():
        p = os.path.join(sound_dir, fname)
        func(p)
        print(f"  ✓ Synthesized {fname} ({os.path.getsize(p)} bytes)")

if __name__ == '__main__':
    script_dir = os.path.dirname(os.path.abspath(__file__))
    target_dir = os.path.join(script_dir, '..', 'sounds')
    print(f"Generating sound assets into {target_dir}...")
    generate_all_sounds(target_dir)
    print("Done!")

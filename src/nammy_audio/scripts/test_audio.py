#!/usr/bin/env python3
# Commercial Hotel Serving Robot v1 — Autonomous Gazebo & ROS 2 Simulation
# Copyright (c) 2026 Naman Harshwal. All Rights Reserved.
# Lead Robotics, Software & Simulation Developer : Naman Harshwal <namanharshwal@gmail.com>
# Hardware, Mechanical Design & Roboroid Owner   : Rajkumar Rao
# License: Proprietary — All Rights Reserved (see LICENSE)
"""
==============================================================================
test_audio.py - Audio & Voice Synthesis Test Utility
Tests all audio cues on the Simulation Audio Engine 2x30W Class-D amplifier.

Maintainer: Naman Harshwal <namanharshwal@gmail.com>
Copyright (c) 2026 Roboroid. All rights reserved.
==============================================================================
"""

import sys
import time
import rclpy
from rclpy.node import Node
from std_msgs.msg import String, Float32

class AudioTester(Node):
    def __init__(self):
        super().__init__('audio_tester')
        self.play_pub = self.create_publisher(String, 'nammy/audio/play', 10)
        self.speak_pub = self.create_publisher(String, 'nammy/audio/speak', 10)
        self.vol_pub = self.create_publisher(Float32, 'nammy/audio/volume', 10)
        time.sleep(0.5)

    def play(self, sound_name: str):
        msg = String()
        msg.data = sound_name
        self.play_pub.publish(msg)
        print(f"  ▶️ Published sound request: '{sound_name}'")

    def speak(self, text: str):
        msg = String()
        msg.data = text
        self.speak_pub.publish(msg)
        print(f"  🗣️ Published TTS request: '{text}'")

    def set_volume(self, vol: float):
        msg = Float32()
        msg.data = vol
        self.vol_pub.publish(msg)
        print(f"  🔊 Published volume request: {int(vol * 100)}%")

def main():
    rclpy.init()
    tester = AudioTester()

    print("=" * 65)
    print("  Roboroid - Simulation Audio Engine Audio & Voice Tester")
    print("=" * 65)

    sounds = [
        ("ready", "System Boot & Online Tone", 1.5),
        ("touch_confirm", "Touch Button Haptic Blip", 0.8),
        ("greeting", "Hospitality Guest Welcome Arpeggio", 1.8),
        ("chime", "Concierge Dual-Tone Bell", 1.8),
        ("obstacle", "Polite Obstacle Warning", 1.2),
        ("arrival", "Delivery Mission Complete Fanfare", 2.2),
        ("warning", "Industrial Caution Alert", 1.5),
        ("estop", "Safety Emergency Siren", 1.5),
    ]

    print("\n[Step 1/2] Testing 8 synthesized robotic & hospitality cues:")
    for s_name, desc, wait_s in sounds:
        print(f"\nTesting '{s_name}' ({desc})...")
        tester.play(s_name)
        time.sleep(wait_s)

    print("\n[Step 2/2] Testing Text-To-Speech (TTS) Voice Engine:")
    tester.speak("Hello! Hotel Serving Robot Simulation service robot is online and ready for deployment.")
    time.sleep(4.0)

    print("\n" + "=" * 65)
    print("  ✅ Audio test sequence completed successfully!")
    print("=" * 65)

    tester.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()

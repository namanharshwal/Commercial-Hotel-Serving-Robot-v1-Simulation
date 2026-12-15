#!/usr/bin/env python3
# Commercial Hotel Serving Robot v1 — Autonomous Gazebo & ROS 2 Simulation
# Copyright (c) 2026 Naman Harshwal. All Rights Reserved.
# Lead Robotics, Software & Simulation Developer : Naman Harshwal <namanharshwal@gmail.com>
# Hardware, Mechanical Design & Roboroid Owner   : Rajkumar Rao
# License: Proprietary — All Rights Reserved (see LICENSE)
"""
==============================================================================
test_touch_button.py - Hardware & Topic Tester for Simulation Touch Button
Monitors live button events from ROS 2 Simulation Simulation Event Topic.

Maintainer: Naman Harshwal <namanharshwal@gmail.com>
Copyright (c) 2026 Roboroid. All rights reserved.
==============================================================================
"""

import sys
import time
import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, String

class TouchTester(Node):
    def __init__(self):
        super().__init__('touch_tester')
        self.raw_count = 0
        self.press_count = 0

        self.sub_raw = self.create_subscription(
            Bool, 'nammy/touch_button/raw', self._on_raw, 10)
        self.sub_state = self.create_subscription(
            Bool, 'nammy/touch_button/state', self._on_state, 10)
        self.sub_event = self.create_subscription(
            String, 'nammy/touch_button/event', self._on_event, 10)

        print("=" * 65)
        print("  Roboroid - Simulation Touch Button Hardware Monitor")
        print("  Listening on: /nammy/touch_button/raw")
        print("                /nammy/touch_button/state")
        print("                /nammy/touch_button/event")
        print("  Press or tap the Simulation touch sensor to see live events...")
        print("=" * 65)

    def _on_raw(self, msg: Bool):
        self.raw_count += 1
        indicator = "🔴 [HIGH / UNTOUCHED]" if not msg.data else "🟢 [LOW / TOUCH DETECTED!]"
        print(f"  [RAW Simulation Event Topic #{self.raw_count:04d}] {indicator}", end='\r')

    def _on_state(self, msg: Bool):
        if msg.data:
            self.press_count += 1
            print(f"\n  👉 [FILTERED STATE] TOUCH SENSOR ACTIVE (Count: {self.press_count})")
        else:
            print(f"\n  ✋ [FILTERED STATE] TOUCH SENSOR RELEASED")

    def _on_event(self, msg: String):
        event = msg.data
        if event == "TAP":
            print(f"  ✨ [EVENT] >>> SINGLE TAP CONFIRMED <<<")
        elif event == "LONG_PRESS":
            print(f"  🔔 [EVENT] >>> LONG PRESS (>= 1.5s) CONFIRMED <<<")
        elif event == "PRESSED":
            print(f"  ⬇️ [EVENT] Finger Contact Initiated")
        elif event == "RELEASED":
            print(f"  ⬆️ [EVENT] Finger Contact Ended")

def main():
    rclpy.init()
    tester = TouchTester()
    try:
        rclpy.spin(tester)
    except KeyboardInterrupt:
        print("\nExiting touch tester.")
    finally:
        tester.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()

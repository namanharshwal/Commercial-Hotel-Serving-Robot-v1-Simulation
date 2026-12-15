#!/usr/bin/env python3
# Commercial Hotel Serving Robot v1 — Autonomous Gazebo & ROS 2 Simulation
# Copyright (c) 2026 Naman Harshwal. All Rights Reserved.
# Lead Robotics, Software & Simulation Developer : Naman Harshwal <namanharshwal@gmail.com>
# Hardware, Mechanical Design & Roboroid Owner   : Rajkumar Rao
# License: Proprietary — All Rights Reserved (see LICENSE)
"""
==============================================================================
touch_button_node.py - Simulation Delivery Acknowledge Button Node
Processes touch input from Simulation Controller Simulation Event Topic via simulated_diff_drive_controller.
Provides event debouncing, tap / long-press detection, and multi-mode actions
(Service Call, Door Release, Emergency Stop, Delivery Acknowledge).

Maintainer: Naman Harshwal <namanharshwal@gmail.com>
Copyright (c) 2026 Roboroid. All rights reserved.
==============================================================================
"""

import time
import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, String, UInt8MultiArray

class TouchButtonNode(Node):
    def __init__(self):
        super().__init__('touch_button_node')

        # Parameters
        self.declare_parameter('mode', 'SERVICE_CALL')  # SERVICE_CALL, DOOR_RELEASE, EMERGENCY_STOP, DELIVERY_ACKNOWLEDGE
        self.declare_parameter('long_press_sec', 1.5)
        self.declare_parameter('auto_audio_feedback', True)
        self.declare_parameter('auto_led_feedback', True)

        self.mode = self.get_parameter('mode').get_parameter_value().string_value
        self.long_press_sec = self.get_parameter('long_press_sec').get_parameter_value().double_value
        self.auto_audio = self.get_parameter('auto_audio_feedback').get_parameter_value().bool_value
        self.auto_led = self.get_parameter('auto_led_feedback').get_parameter_value().bool_value

        # Internal state
        self.is_pressed = False
        self.press_start_time = 0.0
        self.long_press_triggered = False

        # Publishers
        self.state_pub = self.create_publisher(Bool, 'nammy/touch_button/state', 10)
        self.event_pub = self.create_publisher(String, 'nammy/touch_button/event', 10)
        self.service_pub = self.create_publisher(String, 'hotel_service/touch_event', 10)
        self.audio_pub = self.create_publisher(String, 'nammy/audio/play', 10)
        self.led_pub = self.create_publisher(UInt8MultiArray, 'nammy/led/command', 10)
        self.estop_pub = self.create_publisher(Bool, 'emergency_stop', 10)
        self.door_pub = self.create_publisher(Bool, 'nammy/door/release', 10)

        # Subscriber from hardware bridge
        self.raw_sub = self.create_subscription(
            Bool,
            'nammy/touch_button/raw',
            self._on_raw_touch,
            10
        )

        # Periodic timer for long press detection while holding
        self.timer = self.create_timer(0.05, self._timer_callback)

        self.get_logger().info(
            f"✅ [Roboroid] Simulation Touch Button Node initialized on Simulation Event Topic "
            f"(Mode={self.mode}, LongPress={self.long_press_sec}s, Audio={self.auto_audio}, LED={self.auto_led})"
        )

    def _on_raw_touch(self, msg: Bool):
        raw_state = msg.data
        now = time.time()

        if raw_state and not self.is_pressed:
            # Button just pressed
            self.is_pressed = True
            self.press_start_time = now
            self.long_press_triggered = False

            # Publish state and event
            self._publish_state(True)
            self._publish_event("PRESSED")
            self.get_logger().info("👆 [TOUCH] Simulation Touch Sensor Pressed")

            # Feedback on initial touch
            if self.auto_audio:
                self._trigger_audio("touch_confirm")
            if self.auto_led:
                # Hospitality pink flash: R=255, G=80, B=180, BREATHE mode=1, period=600ms
                self._trigger_led(255, 80, 180, mode=1, period_ms=600)

        elif not raw_state and self.is_pressed:
            # Button released
            duration = now - self.press_start_time
            self.is_pressed = False

            self._publish_state(False)
            self._publish_event("RELEASED")

            if not self.long_press_triggered:
                # Was a quick tap
                self.get_logger().info(f"✨ [TOUCH] Simulation Touch Tap Detected (duration={duration:.2f}s)")
                self._publish_event("TAP")
                self._handle_action("TAP")
            else:
                self.get_logger().info(f"⏳ [TOUCH] Simulation Touch Long Press Finished (duration={duration:.2f}s)")

    def _timer_callback(self):
        # Check while button is held
        if self.is_pressed and not self.long_press_triggered:
            now = time.time()
            if (now - self.press_start_time) >= self.long_press_sec:
                self.long_press_triggered = True
                self.get_logger().info(f"🔔 [TOUCH] Simulation Touch Long Press Triggered (>= {self.long_press_sec}s)")
                self._publish_event("LONG_PRESS")
                self._handle_action("LONG_PRESS")

    def _handle_action(self, action_type: str):
        mode = self.mode.upper()

        if mode == "SERVICE_CALL":
            # Hotel service call / Guest greeting mode
            service_msg = String()
            service_msg.data = f"GUEST_TOUCH_{action_type}"
            self.service_pub.publish(service_msg)

            if action_type == "TAP":
                if self.auto_audio:
                    self._trigger_audio("greeting")
                if self.auto_led:
                    # Warm hospitality pink breathe
                    self._trigger_led(255, 105, 180, mode=1, period_ms=1200)
            elif action_type == "LONG_PRESS":
                if self.auto_audio:
                    self._trigger_audio("chime")
                if self.auto_led:
                    # Rainbow sparkle celebration
                    self._trigger_led(0, 200, 255, mode=3, period_ms=2000)

        elif mode == "DOOR_RELEASE":
            # Access control door release mode
            release_msg = Bool()
            release_msg.data = True
            self.door_pub.publish(release_msg)
            if self.auto_audio:
                self._trigger_audio("chime")
            if self.auto_led:
                # Green unlock indication
                self._trigger_led(0, 255, 60, mode=0, period_ms=1000)
            self.get_logger().info("🚪 [DOOR] Access Release pulse transmitted")

        elif mode == "EMERGENCY_STOP":
            # Safety e-stop toggle
            estop_msg = Bool()
            estop_msg.data = True
            self.estop_pub.publish(estop_msg)
            if self.auto_audio:
                self._trigger_audio("estop")
            if self.auto_led:
                # Red emergency strobe
                self._trigger_led(255, 0, 0, mode=4, period_ms=100)
            self.get_logger().warn("🚨 [ESTOP] Touch Button triggered EMERGENCY STOP!")

        elif mode == "DELIVERY_ACKNOWLEDGE":
            # Food delivery complete confirmation
            service_msg = String()
            service_msg.data = "DELIVERY_CONFIRMED"
            self.service_pub.publish(service_msg)
            if self.auto_audio:
                self._trigger_audio("arrival")
            if self.auto_led:
                # Rainbow celebration
                self._trigger_led(0, 255, 128, mode=3, period_ms=1500)
            self.get_logger().info("📦 [DELIVERY] Delivery acknowledged by touch button!")

    def _publish_state(self, state: bool):
        msg = Bool()
        msg.data = state
        self.state_pub.publish(msg)

    def _publish_event(self, event_str: str):
        msg = String()
        msg.data = event_str
        self.event_pub.publish(msg)

    def _trigger_audio(self, sound_name: str):
        msg = String()
        msg.data = sound_name
        self.audio_pub.publish(msg)

    def _trigger_led(self, r: int, g: int, b: int, mode: int = 0, period_ms: int = 1000):
        msg = UInt8MultiArray()
        # [r, g, b, mode, period_low, period_high]
        p_low = period_ms & 0xFF
        p_high = (period_ms >> 8) & 0xFF
        msg.data = [r, g, b, mode, p_low, p_high]
        self.led_pub.publish(msg)

def main(args=None):
    rclpy.init(args=args)
    node = TouchButtonNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()

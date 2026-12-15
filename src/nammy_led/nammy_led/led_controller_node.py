#!/usr/bin/env python3
# Commercial Hotel Serving Robot v1 — Autonomous Gazebo & ROS 2 Simulation
# Copyright (c) 2026 Naman Harshwal. All Rights Reserved.
# Lead Robotics, Software & Simulation Developer : Naman Harshwal <namanharshwal@gmail.com>
# Hardware, Mechanical Design & Roboroid Owner   : Rajkumar Rao
# License: Proprietary — All Rights Reserved (see LICENSE)
"""
Simulation RGB LED State Signaling Node for Commercial Hotel Serving Robot v1.
Provides pure-software optical signaling state updates over ROS 2 without hardware I/O.
"""

import rclpy
from rclpy.node import Node
from std_msgs.msg import String, ColorRGBA, Bool, UInt8MultiArray
from geometry_msgs.msg import Twist
from sensor_msgs.msg import BatteryState

LED_MODE_SOLID = 0
LED_MODE_BREATHE = 1
LED_MODE_BLINK = 2
LED_MODE_RAINBOW = 3
LED_MODE_ALERT = 4
LED_MODE_OFF = 5

COLOR_PRESETS = {
    'OFF': (0, 0, 0, LED_MODE_OFF, 1000),
    'STANDBY': (0, 180, 255, LED_MODE_BREATHE, 2200),
    'TRANSIT': (0, 220, 255, LED_MODE_BREATHE, 1000),
    'NAVIGATING': (0, 220, 255, LED_MODE_BREATHE, 1000),
    'TURNING': (255, 160, 0, LED_MODE_BLINK, 400),
    'REVERSING': (255, 255, 255, LED_MODE_BLINK, 600),
    'OBSTACLE_WAIT': (255, 180, 0, LED_MODE_BREATHE, 1200),
    'DELIVERY_COMPLETE': (0, 0, 0, LED_MODE_RAINBOW, 2000),
    'GUEST_INTERACTION': (255, 80, 180, LED_MODE_SOLID, 1000),
    'DOCKING': (0, 140, 255, LED_MODE_BREATHE, 1200),
    'CHARGING': (0, 255, 60, LED_MODE_BREATHE, 1800),
    'CHARGED_FULL': (0, 255, 50, LED_MODE_SOLID, 1000),
    'LOW_BATTERY': (255, 140, 0, LED_MODE_BLINK, 500),
    'CRITICAL_BATTERY': (255, 0, 0, LED_MODE_ALERT, 350),
    'ESTOP': (255, 0, 0, LED_MODE_BLINK, 250),
    'MAPPING': (20, 80, 255, LED_MODE_BREATHE, 1200),
    'TELEOP': (180, 0, 255, LED_MODE_BREATHE, 1200),
}


class LedControllerNode(Node):
    def __init__(self):
        super().__init__('led_controller_node')
        self.declare_parameter('direct_serial', False)
        self.declare_parameter('enable_state_lighting', True)
        self.declare_parameter('default_preset', 'STANDBY')
        self.enable_state_lighting = bool(self.get_parameter('enable_state_lighting').value)
        default_preset = str(self.get_parameter('default_preset').value)

        self.cmd_raw_pub = self.create_publisher(UInt8MultiArray, 'nammy/led/command_raw', 10)
        self.status_pub = self.create_publisher(String, 'nammy/led/status', 10)

        self.create_subscription(String, 'nammy/led/command', self.command_callback, 10)
        self.create_subscription(ColorRGBA, 'nammy/led/color', self.color_callback, 10)
        self.create_subscription(UInt8MultiArray, 'nammy/led/raw', self.raw_callback, 10)
        self.create_subscription(Bool, '/emergency_stop', self.estop_callback, 10)
        self.create_subscription(BatteryState, 'nammy/battery_state', self.battery_callback, 10)
        self.create_subscription(String, 'nammy/robot_state', self.robot_state_callback, 10)
        self.create_subscription(String, '/hotel_service/status', self.hotel_status_callback, 10)
        self.create_subscription(Twist, 'cmd_vel', self.cmd_vel_callback, 10)
        self.create_subscription(Bool, '/vision/guest_proximity_alert', self.proximity_callback, 10)

        self.last_preset = ""
        self.apply_preset(default_preset)
        self.get_logger().info("[SIM LED] Pure-Simulation Optical Signaling Node initialized.")

    def publish_state(self, r: int, g: int, b: int, mode: int, period_ms: int, label: str = "CUSTOM"):
        raw_msg = UInt8MultiArray()
        raw_msg.data = [int(r) & 0xFF, int(g) & 0xFF, int(b) & 0xFF, int(mode) & 0xFF, period_ms & 0xFF, (period_ms >> 8) & 0xFF]
        self.cmd_raw_pub.publish(raw_msg)
        st = String()
        st.data = f"{label}: RGB({r},{g},{b}) Mode={mode} Period={period_ms}ms"
        self.status_pub.publish(st)

    def apply_preset(self, name: str):
        key = name.strip().upper()
        if key in COLOR_PRESETS and key != self.last_preset:
            r, g, b, mode, period_ms = COLOR_PRESETS[key]
            self.last_preset = key
            self.publish_state(r, g, b, mode, period_ms, key)
            self.get_logger().info(f"[LED] Set preset '{key}' -> RGB({r},{g},{b}) Mode={mode} Period={period_ms}ms")

    def command_callback(self, msg: String):
        self.apply_preset(msg.data)

    def color_callback(self, msg: ColorRGBA):
        self.publish_state(int(msg.r * 255), int(msg.g * 255), int(msg.b * 255), LED_MODE_SOLID, 1000)

    def raw_callback(self, msg: UInt8MultiArray):
        if len(msg.data) >= 4:
            p = (msg.data[4] | (msg.data[5] << 8)) if len(msg.data) >= 6 else 1000
            self.publish_state(msg.data[0], msg.data[1], msg.data[2], msg.data[3], p)

    def estop_callback(self, msg: Bool):
        if msg.data:
            self.apply_preset('ESTOP')

    def battery_callback(self, msg: BatteryState):
        if not self.enable_state_lighting:
            return
        if msg.percentage < 0.20:
            self.apply_preset('LOW_BATTERY')

    def robot_state_callback(self, msg: String):
        if self.enable_state_lighting:
            self.apply_preset(msg.data)

    def hotel_status_callback(self, msg: String):
        if not self.enable_state_lighting:
            return
        st = msg.data.split('|')[0].replace('Status:', '').strip().upper()
        mapping = {
            'DOCKED': 'CHARGING',
            'NAVIGATING': 'TRANSIT',
            'FINE_ALIGNING': 'DOCKING',
            'RETURNING_HOME': 'DOCKING',
            'ARRIVED_AT_TABLE': 'DELIVERY_COMPLETE',
            'EMERGENCY_STOP': 'OBSTACLE_WAIT',
        }
        if st in mapping:
            self.apply_preset(mapping[st])

    def cmd_vel_callback(self, msg: Twist):
        pass

    def proximity_callback(self, msg: Bool):
        if msg.data and self.enable_state_lighting:
            self.apply_preset('OBSTACLE_WAIT')


def main(args=None):
    rclpy.init(args=args)
    node = LedControllerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()

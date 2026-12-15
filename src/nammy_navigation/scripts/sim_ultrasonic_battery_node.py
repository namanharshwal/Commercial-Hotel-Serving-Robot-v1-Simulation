#!/usr/bin/env python3
# Commercial Hotel Serving Robot v1 — Autonomous Gazebo & ROS 2 Simulation
# Copyright (c) 2026 Naman Harshwal. All Rights Reserved.
# Lead Robotics, Software & Simulation Developer : Naman Harshwal <namanharshwal@gmail.com>
# Hardware, Mechanical Design & Roboroid Owner   : Rajkumar Rao
# License: Proprietary — All Rights Reserved (see LICENSE)
"""
Gazebo Simulation Bridge for Nammy v1.1 4-Channel Simulated Ultrasonic Shield & 24V LiFePO4 Battery.

- Samples live 360° /scan cones matching URDF sonar mounts (0°, +30°, -30°, 180°, FOV 15°)
  and publishes sensor_msgs/Range on /sonar/{front,left,right,rear}, feeding `sonar_fusion_node`
  -> /sonar/obstacle_cloud and /nammy/sonar_safety_stop.
- Publishes realistic 24V 30Ah LiFePO4 sensor_msgs/BatteryState on /battery_state driven by
  live linear/angular drive load and DOCKED smart-charging state.
"""

import math
import time
from typing import Dict

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from sensor_msgs.msg import BatteryState, LaserScan, Range
from std_msgs.msg import String


class SimUltrasonicBatteryNode(Node):
    def __init__(self):
        super().__init__('sim_ultrasonic_battery_node')

        self.sonar_specs = {
            'front': (0.0, 'front_sonar_link'),
            'left':  (math.pi / 6.0, 'left_sonar_link'),
            'right': (-math.pi / 6.0, 'right_sonar_link'),
            'rear':  (math.pi, 'rear_sonar_link'),
        }
        self.sonar_pubs: Dict[str, any] = {
            name: self.create_publisher(Range, f'sonar/{name}', 10)
            for name in self.sonar_specs
        }
        self.bat_pub = self.create_publisher(BatteryState, '/battery_state', 10)

        self.scan_sub = self.create_subscription(LaserScan, '/scan', self.on_scan, 10)
        self.cmd_sub = self.create_subscription(Twist, '/cmd_vel', self.on_cmd_vel, 10)
        self.status_sub = self.create_subscription(String, '/hotel_service/status', self.on_status, 10)

        self.lin_vel = 0.0
        self.ang_vel = 0.0
        self.service_state = 'DOCKED'

        # Start slightly below full so recharge delta & patrol draw look realistic
        self.soc = 0.96
        self.last_bat_t = time.time()
        self.create_timer(0.5, self.publish_battery)
        self.get_logger().info("SimUltrasonicBatteryNode active: 4x Simulated Ultrasonic Range + 24V LiFePO4 BatteryState")

    def on_cmd_vel(self, msg: Twist):
        self.lin_vel = abs(msg.linear.x)
        self.ang_vel = abs(msg.angular.z)

    def on_status(self, msg: String):
        self.service_state = msg.data.split('|')[0].replace("Status:", "").strip()

    def on_scan(self, scan: LaserScan):
        half_cone = 0.1309  # +-7.5 deg (15 deg Simulated Ultrasonic cone)
        n = len(scan.ranges)
        if n == 0:
            return
        for name, (center_ang, frame_id) in self.sonar_specs.items():
            best = 3.50
            for idx in range(n):
                ang = scan.angle_min + idx * scan.angle_increment
                diff = abs(math.atan2(math.sin(ang - center_ang), math.cos(ang - center_ang)))
                if diff <= half_cone:
                    r = scan.ranges[idx]
                    if scan.range_min < r < best and not math.isnan(r) and not math.isinf(r):
                        # Account for bumper mount ~0.23m ahead of lidar origin
                        best = max(0.03, r - 0.18)

            msg = Range()
            msg.header.stamp = scan.header.stamp
            msg.header.frame_id = frame_id
            msg.radiation_type = Range.ULTRASOUND
            msg.field_of_view = 0.2618
            msg.min_range = 0.02
            msg.max_range = 3.50
            msg.range = float(best)
            self.sonar_pubs[name].publish(msg)

    def publish_battery(self):
        now = time.time()
        dt = max(0.05, min(2.0, now - self.last_bat_t))
        self.last_bat_t = now

        if self.service_state == 'DOCKED' and self.lin_vel < 0.02:
            current = 4.20  # +4.2A LiFePO4 smart dock charging
            self.soc = min(1.0, self.soc + 0.0012 * dt)
            status = BatteryState.POWER_SUPPLY_STATUS_CHARGING
        else:
            # Base compute draw (~1.4A) + traction load
            current = -(1.4 + 4.8 * self.lin_vel + 2.2 * self.ang_vel)
            # Accelerated educational telemetry scale so patrol drop (~96% -> ~85%) is observable
            self.soc = max(0.20, self.soc - (abs(current) * 0.000045) * dt)
            status = BatteryState.POWER_SUPPLY_STATUS_DISCHARGING

        voltage = 24.4 + 2.8 * self.soc + (0.45 if current > 0 else -0.05 * abs(current))

        msg = BatteryState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'base_link'
        msg.voltage = round(voltage, 2)
        msg.current = round(current, 2)
        msg.charge = round(self.soc * 30.0, 2)
        msg.capacity = 30.0
        msg.design_capacity = 30.0
        msg.percentage = round(self.soc, 4)
        msg.power_supply_status = status
        msg.power_supply_health = BatteryState.POWER_SUPPLY_HEALTH_GOOD
        msg.power_supply_technology = BatteryState.POWER_SUPPLY_TECHNOLOGY_LIFE
        msg.present = True
        self.bat_pub.publish(msg)


def main():
    rclpy.init()
    node = SimUltrasonicBatteryNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()

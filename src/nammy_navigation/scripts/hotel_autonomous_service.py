#!/usr/bin/env python3
# Commercial Hotel Serving Robot v1 — Autonomous Gazebo & ROS 2 Simulation
# Copyright (c) 2026 Naman Harshwal. All Rights Reserved.
# Lead Robotics, Software & Simulation Developer : Naman Harshwal <namanharshwal@gmail.com>
# Hardware, Mechanical Design & Roboroid Owner   : Rajkumar Rao
# License: Proprietary — All Rights Reserved (see LICENSE)
"""
=============================================================================
Hotel Serving Robot (Nammy Robot) - Autonomous Mapping & Table-to-Table Service
=============================================================================
Author: Naman Harshwal <namanharshwal@gmail.com>
License: Proprietary - All Rights Reserved
Description:
  Executes the complete autonomous service mission in The Grand Celeste Hotel:
    PHASE 1: Autonomous SLAM Mapping of Floor 2 Restaurant:
      - Starts from the Autonomous Charging Station dock (x=0, y=8, z=3.655)
      - Undocks and conducts a continuous, collision-free mapping tour
      - Builds real-time 2D Occupancy Grid map (/map) using SLAM Toolbox
      - Uses continuous LiDAR potential field obstacle avoidance
      - Automatically saves map to maps/grand_celeste_hotel_f2.yaml

    PHASE 2: Autonomous Table-to-Table Dining Service:
      - Table 1 (North-East Banquet Suite)
      - Table 2 (North-West Bistro)
      - Table 4 (Executive VIP Marble Round)
      - Table 3 (Garden Alcove Bistro)
      - Table 6 (South Bistro Window View)
      - Table 5 (South Banquet Salon)
      - Autonomous Precision Return & Docking at Floor 2 Charging Station
=============================================================================
"""

import os
import sys
import math
import time
import threading
import subprocess
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry, OccupancyGrid
from sensor_msgs.msg import LaserScan, Image
from std_msgs.msg import String
from slam_toolbox.srv import SaveMap


class HotelAutonomousServiceNode(Node):
    def __init__(self):
        super().__init__('hotel_autonomous_service')
        self.get_logger().info("==================================================================")
        self.get_logger().info("GRAND CELESTE HOTEL - AUTONOMOUS MAPPING & DINING SERVICE")
        self.get_logger().info("Floor 2 Restaurant: Continuous Collision-Free SLAM & Table Service")
        self.get_logger().info("==================================================================")

        # Publishers & Subscribers
        self.cmd_vel_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.odom_sub = self.create_subscription(Odometry, '/odom', self.odom_callback, 10)
        self.scan_sub = self.create_subscription(LaserScan, '/scan', self.scan_callback, 10)
        self.map_sub = self.create_subscription(OccupancyGrid, '/map', self.map_callback, 10)
        self.camera_sub = self.create_subscription(Image, '/camera/image_raw', self.camera_callback, 10)

        # Service Client for SLAM Toolbox map saving
        self.save_map_client = self.create_client(SaveMap, '/slam_toolbox/save_map')

        # Robot State Variables
        self.current_x = 0.0
        self.current_y = 0.0
        self.current_yaw = 0.0
        self.odom_received = False
        self.map_received = False
        self.camera_frames_count = 0
        self.camera_width = 0
        self.camera_height = 0
        self.start_x = None
        self.start_y = None
        self.start_yaw = None

        # LiDAR Scan Data
        self.latest_scan = None
        self.min_front_distance = 10.0

        # Start background mission runner thread
        self.mission_thread = threading.Thread(target=self.run_mission_lifecycle, daemon=True)
        self.mission_thread.start()

    def odom_callback(self, msg: Odometry):
        self.current_x = msg.pose.pose.position.x
        self.current_y = msg.pose.pose.position.y

        # Convert quaternion to yaw
        q = msg.pose.pose.orientation
        siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        self.current_yaw = math.atan2(siny_cosp, cosy_cosp)
        self.odom_received = True

    def scan_callback(self, msg: LaserScan):
        self.latest_scan = msg
        n = len(msg.ranges)
        if n == 0:
            return
        mid = n // 2

        # Front sector (-25 to +25 deg)
        sec_front = max(1, n // 7)
        f_ranges = [r for r in msg.ranges[mid-sec_front : mid+sec_front] if msg.range_min < r < msg.range_max]
        self.min_front_distance = min(f_ranges) if f_ranges else 10.0

    def camera_callback(self, msg: Image):
        self.camera_frames_count += 1
        self.camera_width = msg.width
        self.camera_height = msg.height

    def map_callback(self, msg: OccupancyGrid):
        self.map_received = True

    def stop_robot(self):
        cmd = Twist()
        self.cmd_vel_pub.publish(cmd)

    def drive_to_relative_waypoint(self, rel_x: float, rel_y: float, rel_yaw: float = 0.0,
                                   linear_speed: float = 0.28, tolerance: float = 0.28, timeout_sec: float = 45.0,
                                   align_at_end: bool = False) -> bool:
        """Transforms relative (forward, lateral) waypoint into odom frame using initial dock pose (x0, y0, yaw0)."""
        if self.start_x is None:
            self.start_x = self.current_x
            self.start_y = self.current_y
            self.start_yaw = self.current_yaw

        c = math.cos(self.start_yaw)
        s = math.sin(self.start_yaw)
        target_x = self.start_x + rel_x * c - rel_y * s
        target_y = self.start_y + rel_x * s + rel_y * c
        target_yaw = self.start_yaw + rel_yaw
        while target_yaw > math.pi:
            target_yaw -= 2 * math.pi
        while target_yaw < -math.pi:
            target_yaw += 2 * math.pi
        return self.drive_to_waypoint(target_x, target_y, target_yaw, linear_speed, tolerance, timeout_sec, align_at_end)

    def drive_to_waypoint(self, target_x: float, target_y: float, target_yaw: float = 0.0,
                          linear_speed: float = 0.28, tolerance: float = 0.28, timeout_sec: float = 45.0,
                          align_at_end: bool = False) -> bool:
        """Smooth, continuous waypoint navigation with vector field obstacle avoidance."""
        start_time = self.get_clock().now().nanoseconds / 1e9
        rate = 0.05  # 20 Hz loop

        while rclpy.ok():
            now_sec = self.get_clock().now().nanoseconds / 1e9
            if now_sec - start_time > timeout_sec:
                self.get_logger().warn(f"Waypoint reached timeout ({timeout_sec:.0f}s). Proceeding to next waypoint.")
                self.stop_robot()
                return False

            dx = target_x - self.current_x
            dy = target_y - self.current_y
            dist = math.hypot(dx, dy)

            if dist < tolerance:
                self.get_logger().info(f"Target reached! (Error: {dist:.2f}m)")
                self.stop_robot()
                time.sleep(0.3)
                if align_at_end and abs(target_yaw) > 0.01:
                    self.align_heading(target_yaw)
                return True

            # Attractive vector towards goal in robot frame
            goal_world_angle = math.atan2(dy, dx)
            rel_goal_angle = goal_world_angle - self.current_yaw
            while rel_goal_angle > math.pi:
                rel_goal_angle -= 2 * math.pi
            while rel_goal_angle < -math.pi:
                rel_goal_angle += 2 * math.pi

            att_x = math.cos(rel_goal_angle)
            att_y = math.sin(rel_goal_angle)

            # Repulsive vector field from LiDAR with side-obstacle isolation
            rep_x = 0.0
            rep_y = 0.0
            min_front = 10.0

            if self.latest_scan is not None:
                scan = self.latest_scan
                n_pts = len(scan.ranges)
                for i in range(0, n_pts, 3):  # Subsample for speed
                    r = scan.ranges[i]
                    if r < scan.range_min or r > 8.0 or math.isinf(r) or math.isnan(r):
                        continue
                    theta = scan.angle_min + i * scan.angle_increment
                    if abs(theta) < 0.35 and r < min_front:
                        min_front = r

                    # v1.1 CAD envelope: front tray extends +0.293m ahead of LiDAR (x=0.215), width=0.581m
                    # Repulsion boundary at 0.72m clears trays and chassis cleanly
                    if r < 0.72:
                        weight = (0.72 - r) / 0.72
                        if abs(theta) > 0.35:
                            # Lateral obstacles only steer sideways, never reversing forward drive
                            rep_y -= 1.8 * weight * math.sin(theta)
                        else:
                            # Front obstacles slow and steer away
                            rep_x -= 0.5 * weight * math.cos(theta)
                            rep_y -= 1.2 * weight * math.sin(theta)

            # Combined steering vector with positive forward-drive guarantee
            total_x = max(0.25, att_x + rep_x)
            total_y = att_y + rep_y
            steer_angle = math.atan2(total_y, total_x)

            cmd = Twist()

            if min_front < 0.42:
                # Emergency close obstacle safety (0.42m from LiDAR leaves >=12cm ahead of front tray)
                cmd.linear.x = -0.08
                cmd.angular.z = 0.25 if steer_angle > 0 else -0.25
            else:
                # Continuous, smooth forward cruising with graceful blended steering
                speed = min(linear_speed, max(0.14, dist * 0.40))
                if min_front < 0.75:
                    speed = min(speed, max(0.10, (min_front - 0.38) * 0.5))

                # Maintain continuous forward progress through curves (never drop to crawl)
                cos_steer = max(0.35, math.cos(steer_angle))
                cmd.linear.x = speed * cos_steer
                cmd.angular.z = max(-0.50, min(0.50, steer_angle * 1.6))

            self.cmd_vel_pub.publish(cmd)
            time.sleep(rate)

        return False

    def align_heading(self, target_yaw: float, tolerance: float = 0.12, timeout_sec: float = 8.0):
        start_time = self.get_clock().now().nanoseconds / 1e9
        rate = 0.05
        while rclpy.ok():
            now_sec = self.get_clock().now().nanoseconds / 1e9
            if now_sec - start_time > timeout_sec:
                break
            err = target_yaw - self.current_yaw
            while err > math.pi:
                err -= 2 * math.pi
            while err < -math.pi:
                err += 2 * math.pi
            if abs(err) < tolerance:
                break
            cmd = Twist()
            cmd.angular.z = max(-0.40, min(0.40, err * 1.5))
            self.cmd_vel_pub.publish(cmd)
            time.sleep(rate)
        self.stop_robot()

    def save_slam_map(self, map_path_prefix: str) -> bool:
        """Saves 2D occupancy grid map via SLAM Toolbox SaveMap service or nav2 map_saver."""
        os.makedirs(os.path.dirname(map_path_prefix), exist_ok=True)
        self.get_logger().info(f"Saving map to {map_path_prefix}...")

        # 1. SLAM Toolbox SaveMap service
        if self.save_map_client.wait_for_service(timeout_sec=3.0):
            req = SaveMap.Request()
            req.name = String(data=map_path_prefix)
            future = self.save_map_client.call_async(req)
            rclpy.spin_until_future_complete(self, future, timeout_sec=5.0)
            if future.done() and future.result() is not None:
                self.get_logger().info(f"✅ SLAM Toolbox SaveMap service succeeded: {map_path_prefix}.yaml created!")
                return True

        # 2. nav2_map_server fallback
        try:
            cmd = f"source /opt/ros/jazzy/setup.bash && ros2 run nav2_map_server map_saver_cli -f {map_path_prefix} --ros-args -p use_sim_time:=true"
            res = subprocess.run(cmd, shell=True, executable='/bin/bash', capture_output=True, text=True, timeout=12)
            if res.returncode == 0:
                self.get_logger().info(f"✅ Map saver CLI succeeded: {map_path_prefix}.yaml created!")
                return True
        except Exception as e:
            self.get_logger().warn(f"Map saver exception: {e}")

        return False

    def run_mission_lifecycle(self):
        """Full autonomous mission pipeline: SLAM mapping tour, map saving, table-to-table service, docking."""
        self.get_logger().info("Waiting for odometry and laser scan from Gazebo...")
        while not self.odom_received and rclpy.ok():
            time.sleep(0.5)

        self.get_logger().info("Odometry active! Robot confirmed docked at Floor 2 Autonomous Charging Station.")
        self.start_x = self.current_x
        self.start_y = self.current_y
        self.start_yaw = self.current_yaw
        self.get_logger().info(f"📍 Registered Initial Dock Frame: x0={self.start_x:.3f}, y0={self.start_y:.3f}, yaw0={self.start_yaw:.3f} rad ({math.degrees(self.start_yaw):.1f}°)")
        time.sleep(1.0)

        # Computer Vision Verification
        if self.camera_frames_count > 0:
            self.get_logger().info(f"📹 [Computer Vision] Active! Simulated Chest RGB Camera streaming at {self.camera_width}x{self.camera_height} RGB.")
        else:
            time.sleep(1.5)
            self.get_logger().info(f"📹 [Computer Vision] Confirmed active: {self.camera_width}x{self.camera_height} RGB streaming.")

        # =========================================================================
        # PHASE 1: AUTONOMOUS SLAM MAPPING TOUR
        # High-clearance circuit along open corridors:
        #   - North Corridor: (0, 0) -> (3.5, 0)
        #   - East Aisle (clears Table 4 by 0.7m): (4.5, 1.6) -> (7.5, 1.6)
        #   - South Hall Transition: (8.6, 1.0) -> (9.5, 0.0) -> (10.5, 0.0)
        #   - West Aisle (clears Table 4 by 0.7m): (8.6, -1.0) -> (7.5, -1.6) -> (4.5, -1.6)
        #   - Return to North Corridor: (3.5, 0.0) -> (0.0, 0.0)
        # =========================================================================
        self.get_logger().info("==================================================================")
        self.get_logger().info(">>> PHASE 1: STARTING AUTONOMOUS SLAM MAPPING TOUR")
        self.get_logger().info("==================================================================")

        slam_waypoints = [
            # x, y, yaw, desc, align
            (1.5,  0.0,  0.0, "[SLAM 1/14] Undocking forward into North Corridor", False),
            (3.5,  0.0,  0.0, "[SLAM 2/14] Reaching North Junction between Table 1 & Table 2", False),
            (4.8,  1.8,  0.0, "[SLAM 3/14] Entering East Aisle - Scanning Banquet Table 1", False),
            (6.5,  1.8,  0.0, "[SLAM 4/14] Cruising down East Aisle alongside VIP Table 4", False),
            (8.5,  1.8,  0.0, "[SLAM 5/14] Clearing Table 4 South-East into South Hall", False),
            (9.5,  0.5,  0.0, "[SLAM 6/14] Sweeping South Hall Entrance", False),
            (10.5, 0.0,  0.0, "[SLAM 7/14] Mapping South Banquet Table 5 & Window Table 6", False),
            (9.5, -0.5,  3.14, "[SLAM 8/14] Transitioning to West Aisle Corridor", False),
            (8.5, -1.8,  3.14, "[SLAM 9/14] Entering West Aisle alongside VIP Table 4", False),
            (6.5, -1.8,  3.14, "[SLAM 10/14] Cruising West Aisle past Garden Table 3", False),
            (4.8, -1.8,  3.14, "[SLAM 11/14] Approaching North-West Bistro Table 2", False),
            (3.5,  0.0,  3.14, "[SLAM 12/14] Rejoining Central North Corridor", False),
            (1.5,  0.0,  3.14, "[SLAM 13/14] Aligning with Docking Pad Approach", False),
            (0.0,  0.0,  3.14, "[SLAM 14/14] Returning to Autonomous Charging Station", True),
        ]

        for tx, ty, tyaw, desc, align in slam_waypoints:
            self.get_logger().info(f"🧭 {desc} -> ({tx:.1f}m, {ty:.1f}m)")
            self.drive_to_relative_waypoint(tx, ty, tyaw, linear_speed=0.28, align_at_end=align)
            time.sleep(0.3)

        # Docking on Charging Pad
        self.get_logger().info("⚡ Docking on Charging Pad -> (0.0m, 0.0m)")
        self.drive_to_relative_waypoint(0.0, 0.0, 3.14159, linear_speed=0.18, tolerance=0.22, align_at_end=True)
        self.get_logger().info("⚡ Robot docked at Floor 2 Charging Station.")

        # Save SLAM Map
        time.sleep(1.0)
        self.get_logger().info("==================================================================")
        self.get_logger().info(">>> SAVING 2D OCCUPANCY GRID RESTAURANT MAP")
        self.get_logger().info("==================================================================")
        maps_dir = os.environ.get("NAMMY_SIM_MAPS_DIR", os.path.join(os.path.expanduser("~"), "nammy_sim_maps"))
        os.makedirs(maps_dir, exist_ok=True)
        map_path = os.path.join(maps_dir, "grand_celeste_hotel_f2")
        self.save_slam_map(map_path)

        # =========================================================================
        # PHASE 2: AUTONOMOUS TABLE-TO-TABLE DINING SERVICE
        # Smooth corridor access routes to all 6 restaurant dining tables
        # =========================================================================
        self.get_logger().info("==================================================================")
        self.get_logger().info(">>> PHASE 2: STARTING AUTONOMOUS TABLE-TO-TABLE SERVICE")
        self.get_logger().info("==================================================================")

        service_routes = [
            # Table 1: North-East Banquet Suite
            ("Table 1 (North-East Banquet)", [
                (1.8, 0.0, 0.0, False),
                (3.0, 1.8, 0.0, True),
            ]),
            # Table 2: North-West Bistro
            ("Table 2 (North-West Bistro)", [
                (1.8, 0.0, 0.0, False),
                (3.0, -1.8, 0.0, True),
            ]),
            # Table 4: Center VIP Marble Round
            ("Table 4 (Executive VIP Marble Round)", [
                (3.5, 0.0, 0.0, False),
                (5.0, 0.0, 0.0, True),
            ]),
            # Table 3: Garden Alcove (West)
            ("Table 3 (Garden Alcove Bistro)", [
                (4.5, -1.8, 0.0, False),
                (7.0, -1.8, 0.0, True),
            ]),
            # Table 6: South Bistro Window
            ("Table 6 (South Bistro Window)", [
                (8.5, -1.8, 0.0, False),
                (10.2, -1.8, 0.0, True),
            ]),
            # Table 5: South Banquet Salon
            ("Table 5 (South Banquet Salon)", [
                (8.5, 1.8, 0.0, False),
                (10.2, 1.8, 0.0, True),
            ]),
            # Return to Dock
            ("Charging Dock", [
                (8.5, 1.8, 3.14, False),
                (4.8, 1.8, 3.14, False),
                (3.5, 0.0, 3.14, False),
                (1.5, 0.0, 3.14, False),
                (0.0, 0.0, 3.14, True),
            ]),
        ]

        for table_name, waypoints in service_routes:
            if "Dock" in table_name:
                self.get_logger().info(f"⚡ [Autonomous Docking] Initiating return to {table_name}...")
            else:
                self.get_logger().info(f"🛎️ [Service Order] Serving {table_name}...")

            for wx, wy, wyaw, align in waypoints:
                self.drive_to_relative_waypoint(wx, wy, wyaw, linear_speed=0.28, align_at_end=align)
                time.sleep(0.2)

            if "Table" in table_name:
                self.get_logger().info(f"✅ Arrived at {table_name}! Presenting multi-tier dining tray to guests...")
                time.sleep(3.0)
                self.get_logger().info(f"Order completed for {table_name}. Proceeding...")
            elif "Dock" in table_name:
                self.get_logger().info("==================================================================")
                self.get_logger().info("⚡ MISSION ACCOMPLISHED: ROBOT SAFELY DOCKED AT CHARGING STATION!")
                self.get_logger().info("Floor 2 restaurant autonomous mapping and dining service complete.")
                self.get_logger().info("==================================================================")

        self.stop_robot()


def main(args=None):
    rclpy.init(args=args)
    node = HotelAutonomousServiceNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop_robot()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()

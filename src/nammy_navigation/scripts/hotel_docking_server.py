#!/usr/bin/env python3
# Commercial Hotel Serving Robot v1 — Autonomous Gazebo & ROS 2 Simulation
# Copyright (c) 2026 Naman Harshwal. All Rights Reserved.
# Lead Robotics, Software & Simulation Developer : Naman Harshwal <namanharshwal@gmail.com>
# Hardware, Mechanical Design & Roboroid Owner   : Rajkumar Rao
# License: Proprietary — All Rights Reserved (see LICENSE)
"""
=============================================================================
Hotel Serving Robot (Nammy Robot) - Autonomous Docking & Service Station Server
=============================================================================
Description:
  Centralized hotel delivery, table service, and autonomous docking server.
  Provides:
    - Automatic capture of exact initial starting pose as Home Charging Dock
    - Direct precision autonomous return-to-dock navigation via Nav2
    - Fully customizable, persistent destinations stored in hotel_destinations.json
    - Dynamic point addition via RViz 'Publish Point' or GUI 'Add Current Pose'
    - Real-time 3D markers for Dock Station and Hotel Serving Tables
    - Live JSON topic broadcast (/hotel_service/destinations_list) for companion HUD
    - Multi-table service missions and sequential delivery routines

Author: Naman Harshwal <namanharshwal@gmail.com>
Copyright (c) 2026 Naman Harshwal. All rights reserved.
=============================================================================
"""

import os
import sys
import math
import time
import json
import threading
from typing import Dict, List, Optional, Tuple
from ament_index_python.packages import get_package_share_directory

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from geometry_msgs.msg import PoseStamped, PointStamped, Twist, Point
from visualization_msgs.msg import Marker, MarkerArray
from std_msgs.msg import String, ColorRGBA, Bool
from nav2_msgs.action import NavigateToPose
from nav2_msgs.srv import LoadMap
from action_msgs.msg import GoalStatus
import tf2_ros


class HotelDockingServer(Node):
    def __init__(self):
        super().__init__('hotel_docking_server')

        # File path for persistent destination storage
        pkg_dest = os.path.join(get_package_share_directory('nammy_gazebo'), 'maps', 'hotel_destinations_gazebo.json')
        user_dest = os.path.join(os.path.expanduser('~'), 'nammy_sim_maps', 'hotel_destinations_gazebo.json')
        default_dest = user_dest if os.path.exists(user_dest) else pkg_dest
        self.declare_parameter('dest_file', default_dest)
        self.dest_file_path = str(self.get_parameter('dest_file').value)

        # Parameters
        self.declare_parameter('dock_x', 0.00)
        self.declare_parameter('dock_y', 0.00)
        self.declare_parameter('dock_yaw', 0.00)
        self.declare_parameter('auto_capture_start_dock', True)

        self.dock_x = float(self.get_parameter('dock_x').value)
        self.dock_y = float(self.get_parameter('dock_y').value)
        self.dock_yaw = float(self.get_parameter('dock_yaw').value)
        self.auto_capture_dock = bool(self.get_parameter('auto_capture_start_dock').value)
        self.has_saved_dock_in_file = False

        # Destinations dictionary: key -> (x, y, yaw, label)
        self.destinations: Dict[str, Tuple[float, float, float, str]] = {}
        self.load_destinations()

        self.patrol_queue: List[str] = []
        self.is_patrolling = False

        # State Variables: DOCKED, NAVIGATING, ARRIVED_AT_TABLE, RETURNING_HOME, FINE_DOCKING, FINE_ALIGNING, UNDOCKING, PAUSED, IDLE
        self.state = "IDLE"
        self.active_destination_name = "dock"
        self.active_goal_handle = None
        self.active_goal_pose: Optional[Tuple[float, float, float]] = None
        self.goal_seq = 0
        self.align_seq = 0
        self.dock_retry_count = 0
        self.sonar_safety_stop = False
        self.has_auto_captured_dock = False

        # TF Buffer & Listener for live robot tracking
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        # Publishers
        self.dock_marker_pub = self.create_publisher(MarkerArray, '/docking/station_marker', 10)
        self.table_marker_pub = self.create_publisher(MarkerArray, '/hotel_service/table_markers', 10)
        self.status_pub = self.create_publisher(String, '/hotel_service/status', 10)
        self.dest_list_pub = self.create_publisher(String, '/hotel_service/destinations_list', 10)
        self.cmd_vel_pub = self.create_publisher(Twist, '/cmd_vel', 10)

        # Subscribers
        self.cmd_sub = self.create_subscription(String, '/docking/command', self.command_callback, 10)
        self.goal_pose_sub = self.create_subscription(PoseStamped, '/nammy/goal_pose', self.goal_pose_callback, 10)
        self.click_sub = self.create_subscription(PointStamped, '/clicked_point', self.clicked_point_callback, 10)
        self.estop_sub = self.create_subscription(Bool, '/emergency_stop', self.estop_callback, 10)
        self.sonar_stop_sub = self.create_subscription(Bool, '/nammy/sonar_safety_stop', self.sonar_stop_callback, 10)

        # Nav2 Action Client & Map Client
        self.nav_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.load_map_client = self.create_client(LoadMap, '/map_server/load_map')

        # Timers
        self.marker_timer = self.create_timer(1.0, self.publish_all_markers)
        self.status_timer = self.create_timer(0.5, self.publish_status)
        self.dest_timer = self.create_timer(2.0, self.publish_destinations_list)

        # One-shot timer to capture exact initial robot position as dock once TF settles
        self.init_dock_timer = self.create_timer(2.5, self.init_dock_pose_callback)

        self.get_logger().info("=" * 72)
        self.get_logger().info("NAMMY HOTEL SERVING ROBOT - DOCKING & SERVICE STATION SERVER")
        self.get_logger().info(f"Persistent Config: {self.dest_file_path}")
        self.get_logger().info(f"Loaded Destinations: {list(self.destinations.keys())}")
        self.get_logger().info("=" * 72)

    def load_destinations(self):
        """Load destinations from JSON file or initialize with standard hotel defaults."""
        defaults = {
            "dock": [self.dock_x, self.dock_y, self.dock_yaw, "★ HOME CHARGING DOCK ★"],
            "table_1": [1.60, 0.20, 0.00, "🍽️ TABLE 1 (Dining Room)"],
            "table_2": [2.10, -0.30, -0.52, "☕ TABLE 2 (Lounge Suite)"],
            "table_3": [0.70, -0.15, -0.26, "🛎️ TABLE 3 (Executive Room)"],
            "kitchen": [0.80, 0.25, 0.52, "🧑‍🍳 KITCHEN PICKUP DOCK"],
        }

        if os.path.exists(self.dest_file_path):
            try:
                with open(self.dest_file_path, 'r') as f:
                    data = json.load(f)
                    self.destinations = {k: (float(v[0]), float(v[1]), float(v[2]), str(v[3])) for k, v in data.items()}
                    if "dock" in self.destinations:
                        self.dock_x, self.dock_y, self.dock_yaw, _ = self.destinations["dock"]
                        self.has_saved_dock_in_file = True
                    self.get_logger().info(f"Loaded {len(self.destinations)} destinations from {self.dest_file_path}")
                    return
            except Exception as e:
                self.get_logger().warn(f"Failed to read {self.dest_file_path}: {e}. Initializing defaults.")

        self.destinations = {k: (v[0], v[1], v[2], v[3]) for k, v in defaults.items()}
        self.save_destinations()

    def save_destinations(self):
        """Save destinations dictionary to persistent JSON file."""
        try:
            os.makedirs(os.path.dirname(self.dest_file_path), exist_ok=True)
            data = {k: [round(v[0], 3), round(v[1], 3), round(v[2], 3), v[3]] for k, v in self.destinations.items()}
            with open(self.dest_file_path, 'w') as f:
                json.dump(data, f, indent=2)
            self.get_logger().info(f"Saved {len(self.destinations)} destinations to {self.dest_file_path}")
        except Exception as e:
            self.get_logger().error(f"Failed to save destinations to file: {e}")

    def sonar_stop_callback(self, msg: Bool):
        """Track hardware ultrasonic safety stop interlock."""
        self.sonar_safety_stop = bool(msg.data)

    def _pose_near_dock(self, pose: Optional[Tuple[float, float, float]], dist_tol: float = 0.16, yaw_tol_rad: float = 0.28) -> bool:
        if pose is None:
            return False
        rx, ry, ryaw = pose
        dist = math.hypot(self.dock_x - rx, self.dock_y - ry)
        yaw_err = abs(math.atan2(math.sin(self.dock_yaw - ryaw), math.cos(self.dock_yaw - ryaw)))
        return dist <= dist_tol and yaw_err <= yaw_tol_rad

    def init_dock_pose_callback(self):
        """Preserve calibrated dock pose across restarts; auto-capture only if no dock was saved yet."""
        if self.has_auto_captured_dock:
            return

        pose = self.get_robot_pose()
        if pose is None:
            return

        rx, ry, ryaw = pose
        # Never overwrite an already saved/calibrated charging dock when relaunching Nav2
        if self.has_saved_dock_in_file:
            self.has_auto_captured_dock = True
            self.state = "DOCKED" if self._pose_near_dock(pose) else "IDLE"
            self.publish_all_markers()
            self.publish_destinations_list()
            dist = math.hypot(self.dock_x - rx, self.dock_y - ry)
            self.get_logger().info(
                f"Preserved saved Home Charging Dock ({self.dock_x:.3f}, {self.dock_y:.3f}, {math.degrees(self.dock_yaw):.1f}°); "
                f"robot is {dist:.2f}m away -> initial state: {self.state}"
            )
            self.init_dock_timer.cancel()
            return

        if self.auto_capture_dock:
            self.dock_x = round(rx, 3)
            self.dock_y = round(ry, 3)
            self.dock_yaw = round(ryaw, 3)
            self.destinations["dock"] = (self.dock_x, self.dock_y, self.dock_yaw, "★ HOME CHARGING DOCK ★")
            self.save_destinations()
            self.has_saved_dock_in_file = True
            self.has_auto_captured_dock = True
            self.state = "DOCKED"
            self.publish_all_markers()
            self.publish_destinations_list()
            self.get_logger().info("=" * 68)
            self.get_logger().info(f"★ RECORDED INITIAL STARTING POSE AS DOCK: ({self.dock_x:.3f}, {self.dock_y:.3f}, {math.degrees(self.dock_yaw):.1f}°) ★")
            self.get_logger().info("=" * 68)
            self.init_dock_timer.cancel()

    @staticmethod
    def _normalize_angle(angle: float) -> float:
        return math.atan2(math.sin(angle), math.cos(angle))

    @staticmethod
    def _yaw_from_quaternion(q) -> float:
        siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        return math.atan2(siny_cosp, cosy_cosp)

    def _start_precision_align(self, tx: float, ty: float, tyaw: float, is_docking: bool, goal_seq: int):
        """Launch closed-loop pose + exact clock-heading alignment in a daemon thread."""
        self.align_seq += 1
        a_seq = self.align_seq
        self.state = "FINE_DOCKING" if is_docking else "FINE_ALIGNING"
        self.publish_status()
        threading.Thread(
            target=self.run_closed_loop_precision_align,
            args=(float(tx), float(ty), float(tyaw), bool(is_docking), int(goal_seq), int(a_seq)),
            daemon=True,
        ).start()

    def _schedule_patrol_advance(self, goal_seq: int):
        def _wait_and_advance():
            time.sleep(3.0)
            if rclpy.ok() and self.is_patrolling and self.goal_seq == goal_seq and self.state == "ARRIVED_AT_TABLE":
                self._advance_patrol()
        threading.Thread(target=_wait_and_advance, daemon=True).start()

    def goal_pose_callback(self, msg: PoseStamped):
        """Handle direct /nammy/goal_pose commands from HMI Auto Navigation, Route Planner, or RViz."""
        frame = (msg.header.frame_id or "map").strip()
        if frame not in ("", "map"):
            self.get_logger().warn(f"Ignoring /goal_pose in unsupported frame '{frame}' (expected 'map').")
            return

        tx = float(msg.pose.position.x)
        ty = float(msg.pose.position.y)
        tyaw = self._normalize_angle(self._yaw_from_quaternion(msg.pose.orientation))

        self.is_patrolling = False
        self.patrol_queue.clear()
        self._cancel_active_goal()

        self.active_destination_name = "custom_pin"
        self.active_goal_pose = (tx, ty, tyaw)

        pose = self.get_robot_pose()
        if pose is not None:
            rx, ry, ryaw = pose
            dist_err = math.hypot(tx - rx, ty - ry)
            yaw_err = abs(self._normalize_angle(tyaw - ryaw))
            if dist_err <= 0.09 and yaw_err <= 0.044:
                self.goal_seq += 1
                self.state = "ARRIVED_AT_TABLE"
                self.publish_status()
                self.get_logger().info(
                    f"[GOAL POSE] Already aligned on pin ({tx:.2f}, {ty:.2f}, {math.degrees(tyaw) % 360.0:.1f}°) "
                    f"[{dist_err*100:.1f} cm, {math.degrees(yaw_err):.1f}°]."
                )
                return
            if dist_err <= 0.25:
                self.goal_seq += 1
                self.get_logger().info(
                    f"[GOAL POSE] Within {dist_err*100:.1f} cm of pin — engaging direct closed-loop clock alignment "
                    f"to {math.degrees(tyaw) % 360.0:.1f}°..."
                )
                self._start_precision_align(tx, ty, tyaw, is_docking=False, goal_seq=self.goal_seq)
                return

        self.state = "NAVIGATING"
        self.publish_status()
        self.get_logger().info(
            f"[GOAL POSE] Navigating to pin ({tx:.2f}, {ty:.2f}) | Clock Heading: {math.degrees(tyaw) % 360.0:.1f}°"
        )
        self.send_nav2_goal(tx, ty, tyaw, is_docking=False)

    def get_robot_pose(self) -> Optional[Tuple[float, float, float]]:
        """Lookup robot base_footprint in map frame."""
        for _ in range(3):
            try:
                tf_stamped = self.tf_buffer.lookup_transform(
                    'map', 'base_footprint', rclpy.time.Time(),
                    timeout=rclpy.duration.Duration(seconds=0.1)
                )
                trans = tf_stamped.transform.translation
                rot = tf_stamped.transform.rotation
                yaw = self._yaw_from_quaternion(rot)
                return (trans.x, trans.y, yaw)
            except Exception:
                time.sleep(0.02)
        return None

    def command_callback(self, msg: String):
        """Process incoming hotel service commands."""
        raw_cmd = msg.data.strip()
        cmd = raw_cmd.lower()
        self.get_logger().info(f"Received Hotel Service Command: '{raw_cmd}'")

        if raw_cmd.startswith("set_heading "):
            # Format: set_heading <key> <yaw_rad>
            parts = raw_cmd.split()
            if len(parts) >= 3:
                key = parts[1]
                try:
                    yaw = float(parts[2])
                    if key in self.destinations:
                        x, y, _, label = self.destinations[key]
                        self.destinations[key] = (x, y, round(yaw, 3), label)
                        if key == "dock":
                            self.dock_yaw = round(yaw, 3)
                        self.save_destinations()
                        self.publish_all_markers()
                        self.publish_destinations_list()
                        self.get_logger().info(f"★ Updated heading for '{key}' ({label}) to {yaw:.3f} rad ({math.degrees(yaw):.1f}°) ★")
                except ValueError as e:
                    self.get_logger().error(f"Invalid yaw in set_heading: {e}")
            return

        if raw_cmd.startswith("save_waypoint "):
            # Format: save_waypoint <json_payload>
            payload_str = raw_cmd[len("save_waypoint "):].strip()
            try:
                data = json.loads(payload_str)
                key = str(data.get("key", "")).strip().lower().replace(" ", "_")
                label = str(data.get("label", "")).strip() or f"📍 WAYPOINT {key}"
                x = float(data.get("x", 0.0))
                y = float(data.get("y", 0.0))
                yaw = float(data.get("yaw", 0.0))
                if not key:
                    key = f"point_{len(self.destinations)}"
                self.destinations[key] = (round(x, 3), round(y, 3), round(yaw, 3), label)
                if key == "dock":
                    self.dock_x, self.dock_y, self.dock_yaw = round(x, 3), round(y, 3), round(yaw, 3)
                self.save_destinations()
                self.publish_all_markers()
                self.publish_destinations_list()
                self.get_logger().info(f"★ Saved waypoint '{key}' ({label}) at ({x:.3f}, {y:.3f}, {math.degrees(yaw):.1f}°) ★")
            except Exception as e:
                self.get_logger().error(f"Failed to parse save_waypoint payload: {e}")
            return

        if raw_cmd.startswith("delete_waypoint "):
            key = raw_cmd[len("delete_waypoint "):].strip()
            self.delete_destination(key)
            return

        if raw_cmd.startswith("change_map "):
            map_url = raw_cmd[len("change_map "):].strip()
            self.change_active_map(map_url)
            return

        if cmd in ("dock", "home", "return_to_dock"):
            self.execute_docking_mission()
        elif cmd in ("undock", "step_forward"):
            self.execute_undocking_mission()
        elif cmd in ("set_dock", "record_dock", "save_dock"):
            self.record_current_pose_as_dock()
        elif cmd.startswith("add_current_pose") or cmd.startswith("add_table"):
            parts = raw_cmd.split(maxsplit=1)
            custom_name = parts[1] if len(parts) > 1 else None
            self.add_current_pose(custom_name)
        elif cmd.startswith("delete_point ") or cmd.startswith("remove_point "):
            parts = raw_cmd.split(maxsplit=1)
            if len(parts) > 1:
                self.delete_destination(parts[1].strip())
        elif cmd in ("clear_custom", "clear_waypoints", "clear"):
            self.clear_custom_destinations()
        elif cmd in ("clear_costmap", "reset_costmap", "clear_obstacles"):
            threading.Thread(target=self._clear_nav2_costmaps, daemon=True).start()
        elif cmd in self.destinations:
            self.navigate_to_destination(cmd)
        elif cmd == "patrol":
            self.start_table_patrol()
        elif cmd in ("stop", "halt", "pause"):
            self.emergency_stop()
        elif cmd in ("resume", "unpause", "clear_estop"):
            self.state = "IDLE"
            self.publish_status()
        else:
            self.get_logger().warn(f"Unknown command: '{raw_cmd}'.")

    def clicked_point_callback(self, msg: PointStamped):
        """Handle RViz 'Publish Point' click to register a new custom delivery destination."""
        x = round(msg.point.x, 2)
        y = round(msg.point.y, 2)

        # Orientation points toward center or from current robot pose
        robot_pose = self.get_robot_pose()
        yaw = 0.0
        if robot_pose:
            rx, ry, _ = robot_pose
            yaw = round(math.atan2(y - ry, x - rx), 2)

        idx = len(self.destinations)
        key = f"table_{idx}"
        label = f"🍽️ TABLE {idx} (Custom)"

        self.destinations[key] = (x, y, yaw, label)
        self.save_destinations()
        self.publish_all_markers()
        self.publish_destinations_list()
        self.get_logger().info(f"[RVIZ PUBLISH POINT] Successfully added {label} at ({x:.2f}, {y:.2f})")

    def record_current_pose_as_dock(self):
        """Capture the current robot pose as the Home Charging Dock."""
        pose = self.get_robot_pose()
        if pose is None:
            self.get_logger().error("Cannot set dock: Robot pose transform unavailable.")
            return

        rx, ry, ryaw = pose
        self.dock_x = round(rx, 3)
        self.dock_y = round(ry, 3)
        self.dock_yaw = round(ryaw, 3)
        self.destinations["dock"] = (self.dock_x, self.dock_y, self.dock_yaw, "★ HOME CHARGING DOCK ★")
        self.has_saved_dock_in_file = True
        self.has_auto_captured_dock = True
        self.state = "DOCKED"
        self.save_destinations()
        self.publish_all_markers()
        self.publish_destinations_list()
        self.get_logger().info(f"★ NEW DOCK POSE SET: ({self.dock_x:.3f}, {self.dock_y:.3f}, {math.degrees(self.dock_yaw):.1f}°) ★")

    def add_current_pose(self, custom_label: Optional[str] = None):
        """Save current robot pose as a new destination table."""
        pose = self.get_robot_pose()
        if pose is None:
            self.get_logger().error("Cannot add destination: Robot pose transform unavailable.")
            return

        rx, ry, ryaw = pose
        idx = len(self.destinations)
        key = f"point_{idx}"
        label = custom_label or f"📍 WAYPOINT {idx}"

        self.destinations[key] = (round(rx, 3), round(ry, 3), round(ryaw, 3), label)
        self.save_destinations()
        self.publish_all_markers()
        self.publish_destinations_list()
        self.get_logger().info(f"★ ADDED DESTINATION {label} at ({rx:.3f}, {ry:.3f}, {math.degrees(ryaw):.1f}°) ★")

    def delete_destination(self, key: str):
        """Delete a destination (only dock is protected)."""
        if key == "dock":
            self.get_logger().warn("Cannot delete Home Charging Dock ('dock').")
            return
        if key in self.destinations:
            del self.destinations[key]
            self.save_destinations()
            self.publish_all_markers()
            self.publish_destinations_list()
            self.get_logger().info(f"Deleted destination '{key}'.")

    def _clear_nav2_costmaps(self):
        try:
            import subprocess
            subprocess.run(["ros2", "service", "call", "/global_costmap/clear_entirely_global_costmap", "nav2_msgs/srv/ClearEntireCostmap", "{}"], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
            subprocess.run(["ros2", "service", "call", "/local_costmap/clear_entirely_local_costmap", "nav2_msgs/srv/ClearEntireCostmap", "{}"], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
            self.get_logger().info("★ Nav2 global & local costmaps cleared successfully! ★")
        except Exception as e:
            self.get_logger().warn(f"Failed to clear costmaps: {e}")

    def clear_custom_destinations(self):
        """Remove all dynamically added custom points, preserving defaults."""
        defaults = ["dock", "table_1", "table_2", "table_3", "kitchen"]
        to_del = [k for k in self.destinations if k not in defaults]
        for k in to_del:
            del self.destinations[k]
        self.save_destinations()
        self.publish_all_markers()
        self.publish_destinations_list()
        self.get_logger().info("Cleared all custom waypoints.")

    def change_active_map(self, map_url: str):
        """Request dynamic Nav2 map change via /map_server/load_map service."""
        if not self.load_map_client.wait_for_service(timeout_sec=2.0):
            self.get_logger().warn(f"Nav2 /map_server/load_map service unavailable. (Map: {map_url})")
            return
        req = LoadMap.Request()
        req.map_url = map_url
        future = self.load_map_client.call_async(req)
        self.get_logger().info(f"★ Dispatched dynamic Nav2 map swap to: {map_url} ★")

    def navigate_to_destination(self, dest_key: str):
        """Dispatch Nav2 NavigateToPose goal + closed-loop clock alignment to a registered destination."""
        if dest_key not in self.destinations:
            self.get_logger().error(f"Destination '{dest_key}' not found!")
            return

        self._cancel_active_goal()
        x, y, yaw, label = self.destinations[dest_key]
        yaw = self._normalize_angle(yaw)
        self.active_destination_name = dest_key
        self.active_goal_pose = (x, y, yaw)

        pose = self.get_robot_pose()
        if pose is not None:
            rx, ry, ryaw = pose
            dist_err = math.hypot(x - rx, y - ry)
            yaw_err = abs(self._normalize_angle(yaw - ryaw))
            if dist_err <= 0.09 and yaw_err <= 0.044:
                self.goal_seq += 1
                self.state = "ARRIVED_AT_TABLE"
                self.publish_status()
                self.get_logger().info(
                    f"★ Robot already aligned at {label} ({dist_err*100:.1f} cm, {math.degrees(yaw_err):.1f}°). ★"
                )
                if self.is_patrolling:
                    self._schedule_patrol_advance(self.goal_seq)
                return
            if dist_err <= 0.25:
                self.goal_seq += 1
                self.get_logger().info(
                    f"Robot within {dist_err*100:.1f} cm of {label} — engaging closed-loop clock alignment "
                    f"to {math.degrees(yaw) % 360.0:.1f}°..."
                )
                self._start_precision_align(x, y, yaw, is_docking=False, goal_seq=self.goal_seq)
                return

        self.state = "NAVIGATING"
        self.publish_status()
        self.get_logger().info(f"Dispatching Hotel Delivery to {label} at ({x:.2f}, {y:.2f}, {math.degrees(yaw):.1f}°)...")
        self.send_nav2_goal(x, y, yaw, is_docking=False)

    def _cancel_active_goal(self):
        """Cancel any currently executing Nav2 goal or fine alignment before dispatching a new mission."""
        self.align_seq += 1
        if self.active_goal_handle is not None:
            try:
                self.active_goal_handle.cancel_goal_async()
            except Exception:
                pass
            self.active_goal_handle = None

    def execute_docking_mission(self):
        """Precision autonomous docking directly to the saved charging station pose."""
        if "dock" in self.destinations:
            self.dock_x, self.dock_y, self.dock_yaw, _ = self.destinations["dock"]

        self._cancel_active_goal()
        self.dock_retry_count = 0
        self.active_destination_name = "dock"
        self.active_goal_pose = (self.dock_x, self.dock_y, self.dock_yaw)

        self.get_logger().info("=" * 60)
        self.get_logger().info("AUTONOMOUS DOCKING INITIATED: Returning to Home Charging Dock...")
        self.get_logger().info(f"  Target Dock Pose: ({self.dock_x:.3f}, {self.dock_y:.3f}, {math.degrees(self.dock_yaw):.1f}°)")
        self.get_logger().info("=" * 60)

        pose = self.get_robot_pose()
        if pose is not None:
            rx, ry, ryaw = pose
            dist_err = math.hypot(self.dock_x - rx, self.dock_y - ry)
            yaw_err = abs(self._normalize_angle(self.dock_yaw - ryaw))
            if dist_err <= 0.045 and yaw_err <= 0.044:
                self.goal_seq += 1
                self.state = "DOCKED"
                self.publish_status()
                self.get_logger().info(
                    f"★ Robot already locked at dock ({dist_err*100:.1f} cm, {math.degrees(yaw_err):.1f}°). ★"
                )
                return
            if dist_err <= 0.25:
                self.goal_seq += 1
                self.get_logger().info(
                    f"Robot within {dist_err*100:.1f} cm of dock — engaging direct closed-loop fine alignment..."
                )
                self._start_precision_align(
                    self.dock_x, self.dock_y, self.dock_yaw, is_docking=True, goal_seq=self.goal_seq
                )
                return

        self.state = "RETURNING_HOME"
        self.publish_status()
        # Nav2 navigates cleanly to the saved dock approach pose, then fine alignment finishes to < 4.5 cm / < 2.5°
        self.send_nav2_goal(self.dock_x, self.dock_y, self.dock_yaw, is_docking=True)

    def execute_undocking_mission(self):
        """Creep smoothly forward 0.40m out of the docking station."""
        self._cancel_active_goal()
        self.goal_seq += 1
        self.state = "UNDOCKING"
        self.get_logger().info("Undocking: Stepping forward 0.40m out of charging base...")
        threading.Thread(target=self._run_undock, daemon=True).start()

    def _run_undock(self):
        cmd = Twist()
        cmd.linear.x = 0.14
        cmd.angular.z = 0.0
        start_pose = self.get_robot_pose()
        start_wall = time.time()
        start_sim = self.get_clock().now()
        while rclpy.ok() and self.state == "UNDOCKING":
            elapsed_wall = time.time() - start_wall
            elapsed_sim = (self.get_clock().now() - start_sim).nanoseconds * 1e-9
            if elapsed_wall > 25.0 or (start_pose is None and elapsed_sim > 3.1):
                break
            if start_pose is not None:
                cur_pose = self.get_robot_pose()
                if cur_pose is not None:
                    traveled = math.hypot(cur_pose[0] - start_pose[0], cur_pose[1] - start_pose[1])
                    if traveled >= 0.40:
                        break
            if self.sonar_safety_stop:
                stop_cmd = Twist()
                self.cmd_vel_pub.publish(stop_cmd)
                self.get_logger().warn("Undocking paused due to sonar obstacle alert!")
                self.state = "IDLE"
                return
            self.cmd_vel_pub.publish(cmd)
            time.sleep(0.05)
        # Stop
        stop_cmd = Twist()
        for _ in range(5):
            self.cmd_vel_pub.publish(stop_cmd)
            time.sleep(0.02)
        if self.state == "UNDOCKING":
            self.state = "IDLE"
        self.get_logger().info("Undocking complete. Robot clear of dock.")

    def start_table_patrol(self):
        """Queue all hotel tables for continuous service patrol."""
        keys = [k for k in self.destinations.keys() if k != "dock"]
        self.patrol_queue = keys + ["dock"]
        self.is_patrolling = True
        self.get_logger().info(f"Starting Hotel Patrol Mission: {' -> '.join(self.patrol_queue)}")
        self._advance_patrol()

    def _advance_patrol(self):
        if not self.patrol_queue:
            self.is_patrolling = False
            self.get_logger().info("Hotel Service Patrol Mission Completed!")
            return
        next_dest = self.patrol_queue.pop(0)
        if next_dest == "dock":
            self.execute_docking_mission()
        else:
            self.navigate_to_destination(next_dest)

    def estop_callback(self, msg: Bool):
        """Handle global emergency stop broadcast."""
        if msg.data:
            self.emergency_stop()
        else:
            if self.state in ("EMERGENCY_STOP", "PAUSED"):
                self.state = "IDLE"
                self.publish_status()

    def emergency_stop(self):
        """Immediately halt robot and cancel active Nav2 goal and alignment loop."""
        self.goal_seq += 1
        self.align_seq += 1
        self.state = "EMERGENCY_STOP"
        self.is_patrolling = False
        self.patrol_queue.clear()
        if self.active_goal_handle:
            try:
                self.active_goal_handle.cancel_goal_async()
            except Exception:
                pass
            self.active_goal_handle = None
        stop_cmd = Twist()
        for _ in range(15):
            self.cmd_vel_pub.publish(stop_cmd)
            time.sleep(0.01)
        self.publish_status()
        self.get_logger().warn("🚨 EMERGENCY STOP TRIGGERED: Motors halted, active mission cancelled.")

    def _dispatch_nav2_goal_msg(self, x: float, y: float, yaw: float, is_docking: bool, seq: int):
        if seq != self.goal_seq or self.state == "EMERGENCY_STOP":
            return
        goal_msg = NavigateToPose.Goal()
        goal_msg.pose = PoseStamped()
        goal_msg.pose.header.frame_id = 'map'
        goal_msg.pose.header.stamp = self.get_clock().now().to_msg()
        goal_msg.pose.pose.position.x = float(x)
        goal_msg.pose.pose.position.y = float(y)
        goal_msg.pose.pose.position.z = 0.0
        goal_msg.pose.pose.orientation.z = math.sin(yaw / 2.0)
        goal_msg.pose.pose.orientation.w = math.cos(yaw / 2.0)

        future = self.nav_client.send_goal_async(goal_msg)
        future.add_done_callback(lambda f, s=seq: self._on_goal_accepted(f, is_docking, s))

    def _wait_and_send_nav2_goal(self, x: float, y: float, yaw: float, is_docking: bool, seq: int):
        deadline = time.time() + 25.0
        while rclpy.ok() and time.time() < deadline:
            if seq != self.goal_seq or self.state == "EMERGENCY_STOP":
                return
            if self.nav_client.wait_for_server(timeout_sec=0.5):
                self._dispatch_nav2_goal_msg(x, y, yaw, is_docking, seq)
                return
        if seq == self.goal_seq and self.state != "EMERGENCY_STOP":
            self.get_logger().error("Nav2 NavigateToPose action server did not become ready within 25s!")
            self.state = "IDLE"
            self.publish_status()

    def send_nav2_goal(self, x: float, y: float, yaw: float, is_docking: bool = False):
        """Send target 2D pose to Nav2 NavigateToPose action server without blocking executor."""
        self._cancel_active_goal()
        self.goal_seq += 1
        seq = self.goal_seq

        if self.nav_client.server_is_ready():
            self._dispatch_nav2_goal_msg(x, y, yaw, is_docking, seq)
        else:
            self.get_logger().info("Waiting asynchronously for Nav2 NavigateToPose action server...")
            threading.Thread(
                target=self._wait_and_send_nav2_goal,
                args=(x, y, yaw, is_docking, seq),
                daemon=True,
            ).start()

    def _on_goal_accepted(self, future, is_docking: bool, seq: int):
        if seq != self.goal_seq:
            return
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().warn("Nav2 server rejected destination goal!")
            self.state = "IDLE"
            return
        self.active_goal_handle = goal_handle
        res_future = goal_handle.get_result_async()
        res_future.add_done_callback(lambda f, s=seq: self._on_goal_result(f, is_docking, s))

    def _retry_docking_after_costmap_clear(self, seq: int):
        self._clear_nav2_costmaps()
        time.sleep(0.5)
        if seq == self.goal_seq and self.state == "RETURNING_HOME":
            self.send_nav2_goal(self.dock_x, self.dock_y, self.dock_yaw, is_docking=True)

    def _on_goal_result(self, future, is_docking: bool, seq: int):
        if seq != self.goal_seq or self.state == "EMERGENCY_STOP":
            return
        self.active_goal_handle = None
        status = future.result().status

        if is_docking:
            tx, ty, tyaw = self.dock_x, self.dock_y, self.dock_yaw
        elif self.active_goal_pose is not None:
            tx, ty, tyaw = self.active_goal_pose
        else:
            tx, ty, tyaw = (0.0, 0.0, 0.0)

        pos_tol = 0.045 if is_docking else 0.09
        yaw_tol = 0.044  # ~2.5 degrees exact clock heading tolerance

        if status == GoalStatus.STATUS_SUCCEEDED:
            final_pose = self.get_robot_pose()
            if final_pose is None:
                self.get_logger().warn("Pose TF unavailable at goal finish; running brief closed-loop alignment check...")
                self._start_precision_align(tx, ty, tyaw, is_docking=is_docking, goal_seq=seq)
                return

            fx, fy, fyaw = final_pose
            err_dist = math.hypot(tx - fx, ty - fy)
            err_yaw = abs(self._normalize_angle(tyaw - fyaw))
            if err_dist > pos_tol or err_yaw > yaw_tol:
                label = "dock" if is_docking else self.active_destination_name.upper()
                self.get_logger().info(
                    f"Nav2 finished approach to {label} (Error: {err_dist*100:.1f} cm, {math.degrees(err_yaw):.1f}°). "
                    "Engaging closed-loop position + clock heading alignment..."
                )
                self._start_precision_align(tx, ty, tyaw, is_docking=is_docking, goal_seq=seq)
                return

            if is_docking:
                self.get_logger().info("=" * 68)
                self.get_logger().info("★ ROBOT PERFECTLY DOCKED AT HOME CHARGING STATION! ★")
                self.get_logger().info(f"  Final Position Error: {err_dist*100:.1f} cm | Heading Error: {math.degrees(err_yaw):.1f}°")
                self.get_logger().info("=" * 68)
                self.state = "DOCKED"
            else:
                self.get_logger().info(
                    f"★ ARRIVED AT {self.active_destination_name.upper()} ON CLOCK HEADING "
                    f"({err_dist*100:.1f} cm, {math.degrees(err_yaw):.1f}°) ★"
                )
                self.state = "ARRIVED_AT_TABLE"
                if self.is_patrolling:
                    self._schedule_patrol_advance(seq)
            self.publish_status()
            return

        if status != GoalStatus.STATUS_CANCELED:
            final_pose = self.get_robot_pose()
            if final_pose is not None:
                fx, fy, _ = final_pose
                err_dist = math.hypot(tx - fx, ty - fy)
                if err_dist <= 0.45:
                    label = "dock" if is_docking else self.active_destination_name.upper()
                    self.get_logger().info(
                        f"Nav2 ended at {err_dist*100:.1f} cm from {label} (status {status}); "
                        "completing via closed-loop alignment..."
                    )
                    self._start_precision_align(tx, ty, tyaw, is_docking=is_docking, goal_seq=seq)
                    return

            if is_docking:
                if self.dock_retry_count < 1 and not self.sonar_safety_stop:
                    self.dock_retry_count += 1
                    self.get_logger().warn(f"Docking approach failed (status {status}); clearing costmaps and retrying once...")
                    threading.Thread(target=self._retry_docking_after_costmap_clear, args=(seq,), daemon=True).start()
                    return
                self.get_logger().warn(f"Nav2 failed to reach dock (Status: {status})")
            else:
                self.get_logger().warn(f"Nav2 failed to reach {self.active_destination_name} (Status: {status})")
            self.state = "IDLE"
            self.publish_status()

    def run_closed_loop_fine_docking(self):
        """Backward-compatible wrapper for closed-loop alignment on the Home Charging Dock."""
        self.run_closed_loop_precision_align(
            self.dock_x, self.dock_y, self.dock_yaw, True, self.goal_seq, self.align_seq
        )

    def run_closed_loop_precision_align(
        self,
        tx: float,
        ty: float,
        tyaw: float,
        is_docking: bool = False,
        goal_seq: int = 0,
        align_seq: int = 0,
    ):
        """Precision closed-loop XY + clock-heading alignment with anti-stiction pulsed settle (< 2.5°)."""
        state_name = "FINE_DOCKING" if is_docking else "FINE_ALIGNING"
        self.state = state_name
        start_time = time.time()
        start_sim = self.get_clock().now()
        rate_hz = 12.0
        dt = 1.0 / rate_hz
        dist_tol = 0.045 if is_docking else 0.09
        dist_unlock = dist_tol + 0.035
        yaw_tol = 0.044  # ~2.52 deg
        pos_locked = False
        settled_cycles = 0
        pulse_step = 0

        while (
            rclpy.ok()
            and self.state == state_name
            and goal_seq == self.goal_seq
            and align_seq == self.align_seq
        ):
            elapsed_sim = (self.get_clock().now() - start_sim).nanoseconds * 1e-9
            if time.time() - start_time > 180.0 or elapsed_sim > 28.0:
                self.get_logger().warn(f"[{state_name}] Timeout reached. Concluding alignment check.")
                break

            if self.sonar_safety_stop:
                self.cmd_vel_pub.publish(Twist())
                self.get_logger().warn(f"[{state_name}] Paused by sonar safety stop.", throttle_duration_sec=2.0)
                time.sleep(dt)
                continue

            robot_pose = self.get_robot_pose()
            if robot_pose is None:
                time.sleep(dt)
                continue

            rx, ry, ryaw = robot_pose
            dx = tx - rx
            dy = ty - ry
            dist_err = math.hypot(dx, dy)
            yaw_err = self._normalize_angle(tyaw - ryaw)

            if not pos_locked and dist_err <= dist_tol:
                pos_locked = True
            elif pos_locked and dist_err > dist_unlock:
                pos_locked = False

            cmd = Twist()

            # Phase 1: Position convergence with minimal turning overshoot
            if not pos_locked:
                settled_cycles = 0
                pulse_step = 0
                angle_to_target = math.atan2(dy, dx)
                heading_err = self._normalize_angle(angle_to_target - ryaw)
                reverse = (dist_err <= 0.25) and (abs(heading_err) > (math.pi / 2.0))
                steer_err = self._normalize_angle(heading_err + math.pi) if reverse else heading_err

                if abs(steer_err) > 0.30:
                    cmd.linear.x = 0.0
                    w = max(-0.48, min(0.48, 1.6 * steer_err))
                    if abs(w) < 0.22:
                        w = math.copysign(0.22, steer_err)
                    cmd.angular.z = w
                else:
                    speed = max(0.10, min(0.16, 0.85 * dist_err))
                    cmd.linear.x = -speed if reverse else speed
                    cmd.angular.z = max(-0.32, min(0.32, 1.5 * steer_err))

            # Phase 2: In-place clock heading alignment with pulsed finish below ~8 deg to overcome stiction cleanly
            elif abs(yaw_err) > yaw_tol:
                settled_cycles = 0
                cmd.linear.x = 0.0
                if abs(yaw_err) > 0.14:
                    pulse_step = 0
                    w = max(-0.48, min(0.48, 1.7 * yaw_err))
                    if abs(w) < 0.22:
                        w = math.copysign(0.22, yaw_err)
                    cmd.angular.z = w
                else:
                    # 2 short drive pulses (0.28 rad/s to beat stiction) + 1 settle frame
                    if (pulse_step % 3) != 2:
                        cmd.angular.z = math.copysign(0.28, yaw_err)
                    else:
                        cmd.angular.z = 0.0
                    pulse_step += 1

            # Phase 3: Settled inside both XY and clock yaw tolerances
            else:
                self.cmd_vel_pub.publish(Twist())
                settled_cycles += 1
                if settled_cycles >= 3:
                    break
                time.sleep(dt)
                continue

            self.cmd_vel_pub.publish(cmd)
            time.sleep(dt)

        # Full dead stop
        stop_cmd = Twist()
        for _ in range(5):
            self.cmd_vel_pub.publish(stop_cmd)
            time.sleep(0.02)

        # Abort silently without overwriting state if superseded by another goal or emergency stop
        if goal_seq != self.goal_seq or align_seq != self.align_seq or self.state != state_name:
            return

        final_pose = self.get_robot_pose()
        if final_pose is not None:
            fx, fy, fyaw = final_pose
            final_dist = math.hypot(tx - fx, ty - fy)
            final_yaw_deg = math.degrees(abs(self._normalize_angle(tyaw - fyaw)))
            if is_docking:
                if final_dist <= 0.15 and final_yaw_deg <= 12.0:
                    self.state = "DOCKED"
                    self.get_logger().info("=" * 68)
                    self.get_logger().info("★ ROBOT PERFECTLY DOCKED AT HOME CHARGING STATION! ★")
                    self.get_logger().info(f"  Final Position Error: {final_dist*100:.1f} cm | Heading Error: {final_yaw_deg:.1f}°")
                    self.get_logger().info("=" * 68)
                else:
                    self.state = "IDLE"
                    self.get_logger().warn(
                        f"[FINE DOCKING] Stopped short of dock lock (Error: {final_dist*100:.1f} cm, {final_yaw_deg:.1f}°)."
                    )
            else:
                if final_dist <= 0.16 and final_yaw_deg <= 8.0:
                    self.state = "ARRIVED_AT_TABLE"
                    self.get_logger().info(
                        f"★ ARRIVED AT {self.active_destination_name.upper()} ON CLOCK HEADING "
                        f"({final_dist*100:.1f} cm, {final_yaw_deg:.1f}°) ★"
                    )
                    if self.is_patrolling:
                        self._schedule_patrol_advance(goal_seq)
                else:
                    self.state = "IDLE"
                    self.get_logger().warn(
                        f"[FINE ALIGNING] Stopped short of clock lock for {self.active_destination_name} "
                        f"(Error: {final_dist*100:.1f} cm, {final_yaw_deg:.1f}°)."
                    )
        else:
            self.state = "IDLE"
        self.publish_status()

    def publish_all_markers(self):
        """Broadcast 3D RViz markers for charging station and all service destinations."""
        now = self.get_clock().now().to_msg()

        # 1. Dock Station Baseplate Marker
        dock_array = MarkerArray()
        m_base = Marker()
        m_base.header.frame_id = 'map'
        m_base.header.stamp = now
        m_base.ns = 'docking_station'
        m_base.id = 0
        m_base.type = Marker.CUBE
        m_base.action = Marker.ADD
        m_base.pose.position.x = self.dock_x
        m_base.pose.position.y = self.dock_y
        m_base.pose.position.z = 0.015
        m_base.pose.orientation.z = math.sin(self.dock_yaw / 2.0)
        m_base.pose.orientation.w = math.cos(self.dock_yaw / 2.0)
        m_base.scale.x = 0.50
        m_base.scale.y = 0.45
        m_base.scale.z = 0.03
        m_base.color = ColorRGBA(r=0.05, g=0.75, b=1.0, a=0.85)  # Cyan glowing dock
        dock_array.markers.append(m_base)

        # 3D Floating Hologram Text Banner
        m_text = Marker()
        m_text.header.frame_id = 'map'
        m_text.header.stamp = now
        m_text.ns = 'docking_text'
        m_text.id = 5
        m_text.type = Marker.TEXT_VIEW_FACING
        m_text.action = Marker.ADD
        m_text.pose.position.x = self.dock_x
        m_text.pose.position.y = self.dock_y
        m_text.pose.position.z = 0.58
        m_text.scale.z = 0.10
        m_text.color = ColorRGBA(r=0.0, g=0.9, b=1.0, a=1.0)
        status_str = "CHARGING ACTIVE" if self.state == "DOCKED" else "AVAILABLE"
        m_text.text = f"⚡ CHARGING DOCKING STATION\n[{status_str}]\n({self.dock_x:.2f}, {self.dock_y:.2f})"
        dock_array.markers.append(m_text)

        # 3D Direction Arrow Marker for Dock (Shows Robot Front Heading when Docked)
        m_dock_arr = Marker()
        m_dock_arr.header.frame_id = 'map'
        m_dock_arr.header.stamp = now
        m_dock_arr.ns = 'dock_heading_arrow'
        m_dock_arr.id = 1
        m_dock_arr.type = Marker.ARROW
        m_dock_arr.action = Marker.ADD
        m_dock_arr.pose.position.x = self.dock_x
        m_dock_arr.pose.position.y = self.dock_y
        m_dock_arr.pose.position.z = 0.05
        m_dock_arr.pose.orientation.z = math.sin(self.dock_yaw / 2.0)
        m_dock_arr.pose.orientation.w = math.cos(self.dock_yaw / 2.0)
        m_dock_arr.scale.x = 0.55
        m_dock_arr.scale.y = 0.08
        m_dock_arr.scale.z = 0.08
        m_dock_arr.color = ColorRGBA(r=0.0, g=0.9, b=1.0, a=0.95)  # Cyan arrow
        dock_array.markers.append(m_dock_arr)

        self.dock_marker_pub.publish(dock_array)

        # 2. Hotel Service Tables Markers
        table_array = MarkerArray()
        table_colors = {
            "table_1": ColorRGBA(r=0.1, g=0.8, b=0.3, a=0.85),   # Emerald Green
            "table_2": ColorRGBA(r=0.9, g=0.5, b=0.1, a=0.85),   # Sunset Amber
            "table_3": ColorRGBA(r=0.6, g=0.2, b=0.9, a=0.85),   # Royal Purple
            "kitchen": ColorRGBA(r=0.9, g=0.1, b=0.3, a=0.85),   # Crimson Red
        }

        mid = 10
        for key, (tx, ty, tyaw, tlabel) in self.destinations.items():
            if key == "dock":
                continue

            color = table_colors.get(key, ColorRGBA(r=0.2, g=0.6, b=0.9, a=0.85))

            # Table Cylinder
            m_cyl = Marker()
            m_cyl.header.frame_id = 'map'
            m_cyl.header.stamp = now
            m_cyl.ns = 'hotel_tables'
            m_cyl.id = mid
            m_cyl.type = Marker.CYLINDER
            m_cyl.action = Marker.ADD
            m_cyl.pose.position.x = tx
            m_cyl.pose.position.y = ty
            m_cyl.pose.position.z = 0.18
            m_cyl.scale.x = 0.40
            m_cyl.scale.y = 0.40
            m_cyl.scale.z = 0.36
            m_cyl.color = color
            table_array.markers.append(m_cyl)

            # Platter Tray on Table
            m_tray = Marker()
            m_tray.header.frame_id = 'map'
            m_tray.header.stamp = now
            m_tray.ns = 'hotel_trays'
            m_tray.id = mid + 1
            m_tray.type = Marker.CYLINDER
            m_tray.action = Marker.ADD
            m_tray.pose.position.x = tx
            m_tray.pose.position.y = ty
            m_tray.pose.position.z = 0.38
            m_tray.scale.x = 0.24
            m_tray.scale.y = 0.24
            m_tray.scale.z = 0.03
            m_tray.color = ColorRGBA(r=0.95, g=0.95, b=0.95, a=0.95)
            table_array.markers.append(m_tray)

            # 3D Direction Arrow Marker (Shows Robot Front Arrival Heading)
            m_arr = Marker()
            m_arr.header.frame_id = 'map'
            m_arr.header.stamp = now
            m_arr.ns = 'hotel_table_arrows'
            m_arr.id = mid + 2
            m_arr.type = Marker.ARROW
            m_arr.action = Marker.ADD
            m_arr.pose.position.x = tx
            m_arr.pose.position.y = ty
            m_arr.pose.position.z = 0.42
            m_arr.pose.orientation.z = math.sin(tyaw / 2.0)
            m_arr.pose.orientation.w = math.cos(tyaw / 2.0)
            m_arr.scale.x = 0.50
            m_arr.scale.y = 0.07
            m_arr.scale.z = 0.07
            m_arr.color = ColorRGBA(r=1.0, g=0.85, b=0.2, a=0.95)  # Gold arrow
            table_array.markers.append(m_arr)

            # 3D Floating Table Text
            m_ttl = Marker()
            m_ttl.header.frame_id = 'map'
            m_ttl.header.stamp = now
            m_ttl.ns = 'hotel_table_labels'
            m_ttl.id = mid + 3
            m_ttl.type = Marker.TEXT_VIEW_FACING
            m_ttl.action = Marker.ADD
            m_ttl.pose.position.x = tx
            m_ttl.pose.position.y = ty
            m_ttl.pose.position.z = 0.56
            m_ttl.scale.z = 0.09
            m_ttl.color = ColorRGBA(r=1.0, g=1.0, b=1.0, a=1.0)
            deg_yaw = math.degrees(tyaw) % 360.0
            m_ttl.text = f"{tlabel}\nPose: ({tx:.2f}, {ty:.2f}) | Head: {deg_yaw:.0f}°"
            table_array.markers.append(m_ttl)

            mid += 4

        self.table_marker_pub.publish(table_array)

    def publish_destinations_list(self):
        """Broadcast complete destinations dictionary as JSON string on /hotel_service/destinations_list."""
        data = {k: {"x": round(v[0], 2), "y": round(v[1], 2), "yaw": round(v[2], 2), "label": v[3]} for k, v in self.destinations.items()}
        msg = String()
        msg.data = json.dumps(data)
        self.dest_list_pub.publish(msg)

    def publish_status(self):
        """Publish hotel service status summary string."""
        robot_pose = self.get_robot_pose()
        pose_str = f"({robot_pose[0]:.2f}, {robot_pose[1]:.2f})" if robot_pose else "Unknown"

        dist_str = ""
        if self.active_goal_pose and robot_pose:
            d = math.hypot(self.active_goal_pose[0] - robot_pose[0], self.active_goal_pose[1] - robot_pose[1])
            dist_str = f" | Dist: {d:.2f}m"

        msg = String()
        msg.data = f"Status: {self.state} | Dest: {self.active_destination_name.upper()} | Pose: {pose_str}{dist_str}"
        self.status_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = HotelDockingServer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()

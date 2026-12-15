#!/usr/bin/env python3
# Commercial Hotel Serving Robot v1 — Autonomous Gazebo & ROS 2 Simulation
# Copyright (c) 2026 Naman Harshwal. All Rights Reserved.
# Lead Robotics, Software & Simulation Developer : Naman Harshwal <namanharshwal@gmail.com>
# Hardware, Mechanical Design & Roboroid Owner   : Rajkumar Rao
# License: Proprietary — All Rights Reserved (see LICENSE)
"""
Hotel Food Service & Multi-Capability Mission Director for Nammy v1.1.

Orchestrates realistic dual-tray food & beverage loading, 50 Hz atomic Gazebo
tray-payload tracking (/world/grand_luxury_hotel_world/set_pose_vector), live
table-to-table dish delivery onto dining tables, dynamic corridor obstacle avoidance
(hotel luggage cart + simulated ultrasonic safety shield), Kitchen Reload turnaround,
Autonomous Table Dish Clearing (bussing), touch button delivery acknowledgment,
LED optical signaling, hospitality voice/audio cues, and final precision docking.
"""

import json
import math
import os
from ament_index_python.packages import get_package_share_directory
import threading
import time
from dataclasses import dataclass
from typing import Dict, Optional, Tuple

import gz.transport13
from gz.msgs10 import boolean_pb2, entity_factory_pb2, entity_pb2, pose_v_pb2
import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_msgs.msg import Bool, String
from visualization_msgs.msg import Marker, MarkerArray


WORLD_NAME = "grand_luxury_hotel_world"
TRAY_X = 0.3215
LOWER_TRAY_Z = 0.7812
UPPER_TRAY_Z = 1.0620

TRAY_SLOTS = {
    "upper_left":   (TRAY_X,  0.118, UPPER_TRAY_Z, 0.0),
    "upper_right":  (TRAY_X, -0.118, UPPER_TRAY_Z, 0.0),
    "upper_center": (TRAY_X,  0.000, UPPER_TRAY_Z, 0.0),
    "lower_left":   (TRAY_X,  0.118, LOWER_TRAY_Z, 0.0),
    "lower_right":  (TRAY_X, -0.118, LOWER_TRAY_Z, 0.0),
    "lower_center": (TRAY_X,  0.000, LOWER_TRAY_Z, 0.0),
}

# Verified collision-free tabletop spots inside grand_luxury_hotel.sdf (Floor 2)
DISH_ITEMS = {
    "dish_t1": {
        "model": "order_t1_steak_feast",
        "label": "T1 Steak Dinner",
        "kitchen_pose": (-2.22, 7.62, 4.491, 0.0),
        "tray_slot": "upper_left",
        "table_pose": (2.96, 5.20, 4.646, 0.0),
    },
    "dish_t2": {
        "model": "order_t2_coffee_pastry",
        "label": "T2 Cappuccino & Croissant",
        "kitchen_pose": (-2.22, 7.36, 4.491, 0.0),
        "tray_slot": "lower_left",
        "table_pose": (-3.20, 5.22, 4.406, -1.57),
    },
    "dish_t3": {
        "model": "order_t3_bagel_brunch",
        "label": "T3 Bagel Brunch & Soup",
        "kitchen_pose": (-2.22, 7.10, 4.491, 0.0),
        "tray_slot": "lower_right",
        "table_pose": (-6.50, 0.78, 4.406, 0.0),
    },
    "dish_t4": {
        "model": "order_t4_vip_cloche",
        "label": "T4 VIP Silver Cloche Feast",
        "kitchen_pose": (-2.46, 7.62, 4.491, 0.0),
        "tray_slot": "upper_right",
        "table_pose": (0.00, 0.72, 4.286, 0.0),
    },
    "dish_t5": {
        "model": "order_t5_salad_carafe",
        "label": "T5 Turquoise Salad & Carafe",
        "kitchen_pose": (-2.46, 7.36, 4.491, 0.0),
        "tray_slot": "upper_center",
        "table_pose": (3.68, -3.28, 4.646, 0.0),
    },
    "dish_t6": {
        "model": "order_t6_cake_refreshment",
        "label": "T6 Gateau & Iced Tumblers",
        "kitchen_pose": (-2.46, 7.10, 4.491, 0.0),
        "tray_slot": "lower_right",
        "table_pose": (-3.20, -3.48, 4.406, 0.0),
    },
    "dish_bus": {
        "model": "bussing_cleared_stack",
        "label": "Cleared Tableware Stack",
        "kitchen_pose": (-2.33, 6.67, 4.496, 0.0),  # Sanitizing Return Mat on Kitchen Pass
        "tray_slot": "lower_center",
        "table_pose": (0.38, 1.28, 4.286, 0.3),     # Starts on VIP Table 4 North seat awaiting clearing
    },
}


def quat_from_yaw(yaw: float) -> Tuple[float, float, float, float]:
    h = 0.5 * yaw
    return (math.cos(h), 0.0, 0.0, math.sin(h))


def quat_mul(q1, q2):
    w1, x1, y1, z1 = q1
    w2, x2, y2, z2 = q2
    return (
        w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2,
        w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
        w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
        w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2,
    )


def rotate_vec_by_quat(v, q):
    vx, vy, vz = v
    w, qx, qy, qz = q
    # v' = v + 2*w*(q_xyz x v) + 2*(q_xyz x (q_xyz x v))
    cx1 = qy * vz - qz * vy
    cy1 = qz * vx - qx * vz
    cz1 = qx * vy - qy * vx
    cx2 = qy * cz1 - qz * cy1
    cy2 = qz * cx1 - qx * cz1
    cz2 = qx * cy1 - qy * cx1
    return (
        vx + 2.0 * (w * cx1 + cx2),
        vy + 2.0 * (w * cy1 + cy2),
        vz + 2.0 * (w * cz1 + cz2),
    )


@dataclass
class DishState:
    key: str
    location: str  # "KITCHEN", "ON_TRAY", "ON_TABLE", "RETURNED"
    world_pose: Tuple[float, float, float, float]


class HotelFoodServiceDirector(Node):
    def __init__(self):
        super().__init__('hotel_food_service_director')
        self.declare_parameter('auto_start', True)
        self.declare_parameter('initial_delay_sec', 6.0)
        self.auto_start = bool(self.get_parameter('auto_start').value)
        self.initial_delay_sec = float(self.get_parameter('initial_delay_sec').value)

        # ROS Publishers
        self.dock_cmd_pub = self.create_publisher(String, '/docking/command', 10)
        self.goal_pose_pub = self.create_publisher(PoseStamped, '/nammy/goal_pose', 10)
        self.led_pub = self.create_publisher(String, '/nammy/led/command', 10)
        self.audio_play_pub = self.create_publisher(String, '/nammy/audio/play', 10)
        self.audio_speak_pub = self.create_publisher(String, '/nammy/audio/speak', 10)
        self.face_emotion_pub = self.create_publisher(String, '/nammy/robot_face/emotion', 10)
        self.tts_speech_pub = self.create_publisher(String, '/nammy/tts/speech', 10)
        self.touch_raw_pub = self.create_publisher(Bool, '/nammy/touch_button/raw', 10)
        self.food_status_pub = self.create_publisher(String, '/hotel_food/status', 10)
        self.marker_pub = self.create_publisher(MarkerArray, '/hotel_food/markers', 10)

        # ROS Subscribers
        self.status_sub = self.create_subscription(String, '/hotel_service/status', self.on_service_status, 10)
        self.odom_sub = self.create_subscription(Odometry, '/odometry/filtered', self.on_odom, 10)
        self.cmd_sub = self.create_subscription(String, '/hotel_food/command', self.on_food_cmd, 10)

        # Shared Service State
        self.state_lock = threading.Lock()
        self.dock_state = "UNKNOWN"
        self.dock_dest = "dock"
        self.dock_pose_xy = (0.0, 0.0)
        self.odom_xy = (0.0, 0.0)
        self.mission_phase = "INITIALIZING"
        self.mission_active = False
        self.vision_summary = ""

        # Gazebo live robot world pose (ground truth from SceneBroadcaster)
        self.gz_pose_lock = threading.Lock()
        self.gz_robot_pos: Optional[Tuple[float, float, float]] = None
        self.gz_robot_quat: Tuple[float, float, float, float] = (1.0, 0.0, 0.0, 0.0)

        # Dish inventory tracking
        self.dishes: Dict[str, DishState] = {}
        self.cart_present = False
        self.spawned_done = False

        # Gazebo Transport
        self.gz_node = gz.transport13.Node()
        self.gz_node.subscribe(
            pose_v_pb2.Pose_V,
            f"/world/{WORLD_NAME}/dynamic_pose/info",
            self.on_gz_dynamic_pose,
        )

        # Background threads
        self._stop_evt = threading.Event()
        self.tray_thread = threading.Thread(target=self.tray_pose_loop, daemon=True)
        self.tray_thread.start()

        self.create_timer(1.0, self.publish_status_and_markers)
        threading.Thread(target=self.run_startup_and_mission, daemon=True).start()

        self.get_logger().info("HotelFoodServiceDirector ready (50 Hz Gazebo Tray Lock + Multi-Task Controller)")

    # ------------------------------------------------------------------
    # ROS / Gazebo Callbacks
    # ------------------------------------------------------------------
    def on_service_status(self, msg: String):
        parts = [p.strip() for p in msg.data.split('|')]
        with self.state_lock:
            for p in parts:
                if p.startswith("Status:"):
                    self.dock_state = p.replace("Status:", "").strip()
                elif p.startswith("Dest:"):
                    self.dock_dest = p.replace("Dest:", "").strip()
                elif p.startswith("Pose:"):
                    try:
                        xy = p.replace("Pose:", "").strip().strip("()")
                        sx, sy = xy.split(",")
                        self.dock_pose_xy = (float(sx), float(sy))
                    except Exception:
                        pass

    def on_odom(self, msg: Odometry):
        with self.state_lock:
            self.odom_xy = (msg.pose.pose.position.x, msg.pose.pose.position.y)

    def on_food_cmd(self, msg: String):
        cmd = msg.data.strip().lower()
        if cmd == "start_full_service" and not self.mission_active:
            threading.Thread(target=self.execute_full_multi_task_shift, daemon=True).start()

    def on_gz_dynamic_pose(self, msg: pose_v_pb2.Pose_V):
        for p in msg.pose:
            if p.name in ("nammy_robot", "nammy"):
                with self.gz_pose_lock:
                    self.gz_robot_pos = (p.position.x, p.position.y, p.position.z)
                    self.gz_robot_quat = (
                        p.orientation.w,
                        p.orientation.x,
                        p.orientation.y,
                        p.orientation.z,
                    )
                break

    # ------------------------------------------------------------------
    # Gazebo World Spawn / Remove / 50Hz Tray Pose Lock
    # ------------------------------------------------------------------
    def spawn_model_uri(self, entity_name: str, model_uri: str, x: float, y: float, z: float, yaw: float) -> bool:
        req = entity_factory_pb2.EntityFactory()
        req.name = entity_name
        req.sdf_filename = ""
        qw, qx, qy, qz = quat_from_yaw(yaw)
        req.pose.position.x = float(x)
        req.pose.position.y = float(y)
        req.pose.position.z = float(z)
        req.pose.orientation.w = qw
        req.pose.orientation.x = qx
        req.pose.orientation.y = qy
        req.pose.orientation.z = qz

        model_dir = model_uri.replace("model://", "")
        sdf_path = os.path.join(get_package_share_directory("nammy_gazebo"), "models", model_dir, "model.sdf")
        with open(sdf_path, "r") as f:
            sdf_txt = f.read()
        import re
        sdf_txt = re.sub(r'<model\s+name="[^"]+">', f'<model name="{entity_name}">', sdf_txt, count=1)
        req.sdf = sdf_txt

        ok, rep = self.gz_node.request(
            f"/world/{WORLD_NAME}/create",
            req,
            entity_factory_pb2.EntityFactory,
            boolean_pb2.Boolean,
            8000,
        )
        res = bool(ok and rep and rep.data)
        self.get_logger().info(f"Spawn '{entity_name}' ({model_uri}) @ ({x:.2f},{y:.2f},{z:.3f}) -> {res}")
        return res

    def remove_model(self, entity_name: str) -> bool:
        req = entity_pb2.Entity()
        req.name = entity_name
        req.type = entity_pb2.Entity.MODEL
        ok, rep = self.gz_node.request(
            f"/world/{WORLD_NAME}/remove",
            req,
            entity_pb2.Entity,
            boolean_pb2.Boolean,
            5000,
        )
        return bool(ok and rep and rep.data)

    def set_static_model_pose(self, entity_name: str, x: float, y: float, z: float, yaw: float):
        pv = pose_v_pb2.Pose_V()
        p = pv.pose.add()
        p.name = entity_name
        p.position.x = float(x)
        p.position.y = float(y)
        p.position.z = float(z)
        qw, qx, qy, qz = quat_from_yaw(yaw)
        p.orientation.w = qw
        p.orientation.x = qx
        p.orientation.y = qy
        p.orientation.z = qz
        self.gz_node.request(
            f"/world/{WORLD_NAME}/set_pose_vector",
            pv,
            pose_v_pb2.Pose_V,
            boolean_pb2.Boolean,
            250,
        )

    def setup_kitchen_and_tables(self):
        # Wait until Gazebo robot pose arrives so we know world plugin is live
        for _ in range(60):
            with self.gz_pose_lock:
                if self.gz_robot_pos is not None:
                    break
            time.sleep(0.25)

        for key, spec in DISH_ITEMS.items():
            if key == "dish_bus":
                px, py, pz, pyaw = spec["table_pose"]
                loc = "ON_TABLE"
            else:
                px, py, pz, pyaw = spec["kitchen_pose"]
                loc = "KITCHEN"
            if not self.spawn_model_uri(key, f"model://{spec['model']}", px, py, pz, pyaw):
                self.remove_model(key)
                self.spawn_model_uri(key, f"model://{spec['model']}", px, py, pz, pyaw)
            self.dishes[key] = DishState(key=key, location=loc, world_pose=(px, py, pz, pyaw))
        self.spawned_done = True

    def tray_pose_loop(self):
        """50 Hz atomic world pose update keeping ON_TRAY items flush on Nammy's two trays."""
        while not self._stop_evt.is_set() and rclpy.ok():
            with self.gz_pose_lock:
                rpos = self.gz_robot_pos
                rquat = self.gz_robot_quat

            if rpos is not None and self.spawned_done:
                with self.state_lock:
                    on_tray = [d for d in self.dishes.values() if d.location == "ON_TRAY"]
                if on_tray:
                    pv = pose_v_pb2.Pose_V()
                    rx, ry, rz = rpos
                    for d in on_tray:
                        lx, ly, lz, lyaw = TRAY_SLOTS[DISH_ITEMS[d.key]["tray_slot"]]
                        dx, dy, dz = rotate_vec_by_quat((lx, ly, lz), rquat)
                        qw, qx, qy, qz = quat_mul(rquat, quat_from_yaw(lyaw))
                        p = pv.pose.add()
                        p.name = d.key
                        p.position.x = rx + dx
                        p.position.y = ry + dy
                        p.position.z = rz + dz
                        p.orientation.w = qw
                        p.orientation.x = qx
                        p.orientation.y = qy
                        p.orientation.z = qz
                    self.gz_node.request(
                        f"/world/{WORLD_NAME}/set_pose_vector",
                        pv,
                        pose_v_pb2.Pose_V,
                        boolean_pb2.Boolean,
                        200,
                    )
            time.sleep(0.02)

    def move_dish_to_tray(self, key: str):
        with self.state_lock:
            if key in self.dishes:
                self.dishes[key].location = "ON_TRAY"
        self.get_logger().info(f"[TRAY LOAD] Loaded '{DISH_ITEMS[key]['label']}' -> {DISH_ITEMS[key]['tray_slot']}")

    def deliver_dish_to_table(self, key: str):
        px, py, pz, pyaw = DISH_ITEMS[key]["table_pose"]
        with self.state_lock:
            if key in self.dishes:
                self.dishes[key].location = "ON_TABLE"
                self.dishes[key].world_pose = (px, py, pz, pyaw)
        time.sleep(0.06)
        self.set_static_model_pose(key, px, py, pz, pyaw)
        self.get_logger().info(f"[TABLE SERVE] Placed '{DISH_ITEMS[key]['label']}' cleanly onto table @ ({px:.2f},{py:.2f},{pz:.3f})")

    def return_dish_to_kitchen(self, key: str):
        px, py, pz, pyaw = DISH_ITEMS[key]["kitchen_pose"]
        with self.state_lock:
            if key in self.dishes:
                self.dishes[key].location = "RETURNED"
                self.dishes[key].world_pose = (px, py, pz, pyaw)
        time.sleep(0.06)
        self.set_static_model_pose(key, px, py, pz, pyaw)
        self.get_logger().info(f"[KITCHEN RETURN] Offloaded '{DISH_ITEMS[key]['label']}' onto Kitchen Sanitizing Mat")

    # ------------------------------------------------------------------
    # Multi-Modal Helpers (LED, Audio, Voice, Touch Confirm, Nav2)
    # ------------------------------------------------------------------
    def pub_str(self, pub, text: str):
        m = String()
        m.data = text
        pub.publish(m)

    def set_led(self, preset: str):
        self.pub_str(self.led_pub, preset)

    def play_cue(self, cue: str):
        self.pub_str(self.audio_play_pub, cue)

    def announce(self, emotion: str, speech: str):
        self.pub_str(self.face_emotion_pub, emotion)
        self.pub_str(self.tts_speech_pub, speech)
        self.pub_str(self.audio_speak_pub, speech)
        self.get_logger().info(f"[CONCIERGE · {emotion}] \"{speech}\"")

    def simulate_guest_touch_confirm(self):
        b = Bool()
        b.data = True
        self.touch_raw_pub.publish(b)
        time.sleep(0.22)
        b.data = False
        self.touch_raw_pub.publish(b)
        self.play_cue("touch_confirm")

    def send_dock_cmd(self, cmd: str):
        self.pub_str(self.dock_cmd_pub, cmd)
        self.get_logger().info(f"[NAV CMD] -> '{cmd}'")

    def clear_costmaps(self):
        self.pub_str(self.dock_cmd_pub, "clear_costmap")
        time.sleep(0.8)

    def send_goal_pin(self, x: float, y: float, yaw: float):
        msg = PoseStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "map"
        msg.pose.position.x = float(x)
        msg.pose.position.y = float(y)
        qw, qx, qy, qz = quat_from_yaw(yaw)
        msg.pose.orientation.w = qw
        msg.pose.orientation.x = qx
        msg.pose.orientation.y = qy
        msg.pose.orientation.z = qz
        self.goal_pose_pub.publish(msg)
        self.get_logger().info(f"[CUSTOM PIN GOAL] -> ({x:.2f}, {y:.2f}, {math.degrees(yaw):.1f} deg)")

    def wait_for_arrival(self, target_dest: str, target_states=("ARRIVED_AT_TABLE", "DOCKED"), timeout_s: float = 540.0, monitor_cart_xy=None, allow_retry: bool = True) -> bool:
        t0 = time.time()
        saw_leaving = False
        cart_triggered = False
        idle_since = None
        retries = 0
        while rclpy.ok() and (time.time() - t0) < timeout_s:
            with self.state_lock:
                st = self.dock_state
                dst = self.dock_dest
                rx, ry = self.dock_pose_xy
            if st in ("NAVIGATING", "RETURNING_HOME", "FINE_ALIGNING", "FINE_DOCKING", "UNDOCKING"):
                saw_leaving = True
                idle_since = None

            # Auto-recover immediately if Nav2 aborted to IDLE (Status 6) instead of waiting for timeout
            if allow_retry and saw_leaving and st == "IDLE" and target_dest.lower() != "custom_pin" and retries < 2:
                if idle_since is None:
                    idle_since = time.time()
                elif (time.time() - idle_since) > 3.5:
                    retries += 1
                    idle_since = None
                    saw_leaving = False
                    self.get_logger().warn(f"Nav aborted before {target_dest}; clearing costmaps and retrying ({retries}/2)...")
                    self.clear_costmaps()
                    self.send_dock_cmd(target_dest)
                    time.sleep(1.0)
                    continue

            # Dynamic Obstacle Courtesy Check when driving near spawned luggage cart
            if monitor_cart_xy is not None and not cart_triggered:
                dist_cart = math.hypot(rx - monitor_cart_xy[0], ry - monitor_cart_xy[1])
                if dist_cart < 1.38 and st == "NAVIGATING":
                    cart_triggered = True
                    self.mission_phase = "TASK 2: DYNAMIC LUGGAGE CART OBSTACLE AVOIDANCE"
                    self.set_led("OBSTACLE_WAIT")
                    self.play_cue("obstacle")
                    self.announce("CONCERNED", "Bellhop luggage cart in corridor — holding politely and recalculating safe path.")
                    self.send_dock_cmd("stop")
                    time.sleep(2.4)
                    self.set_led("TRANSIT")
                    self.send_dock_cmd(target_dest)
                    time.sleep(1.0)
                    continue

            if dst.strip().upper() == target_dest.strip().upper() and st in target_states and (saw_leaving or (time.time() - t0) > 4.0):
                return True
            time.sleep(0.25)
        self.get_logger().warn(f"Timeout waiting for arrival at {target_dest}")
        return False

    # ------------------------------------------------------------------
    # Full Multi-Task Shift Lifecycle
    # ------------------------------------------------------------------
    def run_startup_and_mission(self):
        time.sleep(self.initial_delay_sec)
        # Wait for Nav2 + hotel_docking_server to stabilize
        for _ in range(120):
            with self.state_lock:
                if self.dock_state in ("DOCKED", "IDLE"):
                    break
            time.sleep(0.5)
        self.setup_kitchen_and_tables()
        self.mission_phase = "READY: KITCHEN STAGED"
        if self.auto_start:
            time.sleep(2.5)
            self.execute_full_multi_task_shift()

    def serve_table_sequence(self, dest_key: str, dish_key: str, guest_line: str):
        self.mission_phase = f"SERVING {dest_key.upper()}: {DISH_ITEMS[dish_key]['label']}"
        self.set_led("TRANSIT")
        self.send_dock_cmd(dest_key)
        self.wait_for_arrival(dest_key, timeout_s=540.0)
        self.set_led("DELIVERY_COMPLETE")
        self.play_cue("arrival")
        self.announce("EXCITED", guest_line)
        time.sleep(2.2)
        self.set_led("GUEST_INTERACTION")
        self.simulate_guest_touch_confirm()
        self.deliver_dish_to_table(dish_key)
        time.sleep(2.6)

    def execute_full_multi_task_shift(self):
        self.mission_active = True
        self.get_logger().info("=" * 72)
        self.get_logger().info("STARTING MULTI-TASK HOSPITALITY SHIFT (COURSE 1 + OBSTACLE + COURSE 2 + BUSSING + DOCK)")
        self.get_logger().info("=" * 72)

        # TASK 1: Undock & Kitchen Course-1 Loading
        self.mission_phase = "TASK 1: KITCHEN PREP PICKUP (LOADING 4 GOURMET COURSES)"
        self.set_led("STANDBY")
        self.play_cue("ready")
        self.announce("GREETING", "Good evening! Starting dining room service. Proceeding to Chef's Kitchen Pass.")
        self.send_dock_cmd("undock")
        time.sleep(5.5)

        self.set_led("TRANSIT")
        self.clear_costmaps()
        self.send_dock_cmd("kitchen")
        self.wait_for_arrival("kitchen", timeout_s=240.0)

        self.set_led("GUEST_INTERACTION")
        self.play_cue("chime")
        self.announce("HAPPY", "Chef Pass aligned. Loading Course 1 onto Upper and Lower Service Trays.")
        for dk in ("dish_t1", "dish_t4", "dish_t2", "dish_t3"):
            self.move_dish_to_tray(dk)
            time.sleep(0.45)
        time.sleep(3.5)

        # TASK 2 + TASK 3A: Table 1 -> Dynamic Luggage Cart Obstacle Avoidance -> Table 2 -> VIP Table 4 -> Table 3
        self.serve_table_sequence(
            "table_1", "dish_t1",
            "Good evening Table 1! Please enjoy your gourmet grilled steak dinner from my upper tray."
        )

        # Spawn hotel luggage cart cleanly in central corridor before departing for Table 2
        cart_world = (-0.45, 5.75, 3.625, 0.35)  # map=(2.25, -0.45) — wide open central hall
        self.remove_model("hotel_luggage_cart")
        self.spawn_model_uri("hotel_luggage_cart", "model://hotel_luggage_cart", *cart_world)
        self.cart_present = True
        time.sleep(1.5)

        self.mission_phase = "TASK 2+3: CORRIDOR OBSTACLE AVOIDANCE -> TABLE 2"
        self.set_led("TRANSIT")
        self.send_dock_cmd("table_2")
        self.wait_for_arrival("table_2", timeout_s=540.0, monitor_cart_xy=(2.25, -0.45))

        self.set_led("DELIVERY_COMPLETE")
        self.play_cue("arrival")
        self.announce("EXCITED", "Table 2, thank you for your patience. Your cappuccino and pastry service is on my lower tray.")
        time.sleep(2.2)
        self.set_led("GUEST_INTERACTION")
        self.simulate_guest_touch_confirm()
        self.deliver_dish_to_table("dish_t2")
        time.sleep(2.5)

        for _ in range(3):
            if self.remove_model("hotel_luggage_cart"):
                break
            time.sleep(0.4)
        self.cart_present = False

        # VIP Table 4 (Silver Cloche Showcase!)
        self.serve_table_sequence(
            "table_4", "dish_t4",
            "Welcome VIP guests at Table 4! Serving your chef special stainless cloche platter."
        )

        # Table 3 (Garden Alcove)
        self.serve_table_sequence(
            "table_3", "dish_t3",
            "Garden Alcove Table 3, your artisan bagel brunch and soup are ready."
        )

        # TASK 4: Autonomous Kitchen Reload Turnaround (Course Batch 2)
        self.mission_phase = "TASK 4: KITCHEN RELOAD TURNAROUND (COURSE BATCH 2)"
        self.set_led("TRANSIT")
        self.play_cue("greeting")
        self.announce("PROUD", "Course Batch 1 complete. Returning to Chef Kitchen Pass to load Courses 5 and 6.")
        self.clear_costmaps()
        self.send_dock_cmd("kitchen")
        self.wait_for_arrival("kitchen", timeout_s=540.0)

        self.set_led("GUEST_INTERACTION")
        self.play_cue("chime")
        for dk in ("dish_t5", "dish_t6"):
            self.move_dish_to_tray(dk)
            time.sleep(0.6)
        time.sleep(3.0)

        # Serve Tables 5 & 6
        self.clear_costmaps()
        self.serve_table_sequence(
            "table_5", "dish_t5",
            "South Banquet Table 5, your Mediterranean salad medley and sparkling carafe are served."
        )
        self.serve_table_sequence(
            "table_6", "dish_t6",
            "Table 6 by the window, enjoy your berry gateau and chilled iced tea."
        )

        # TASK 5: Custom Pin Navigation + Autonomous Dish Clearing / Bussing -> Kitchen Return
        self.mission_phase = "TASK 5: CUSTOM PIN DISPATCH & TABLE BUSSING CLEARANCE"
        self.set_led("TRANSIT")
        self.announce("CURIOUS", "Switching to Dish Clearing mode. Routing via custom coordinate pin to VIP Table 4 North.")
        self.send_goal_pin(5.75, 0.85, -0.45)
        self.wait_for_arrival("custom_pin", timeout_s=540.0)

        self.set_led("GUEST_INTERACTION")
        self.play_cue("touch_confirm")
        self.announce("HELPFUL", "Collecting cleared tableware stack onto Lower Bussing Tray for kitchen sanitization.")
        self.move_dish_to_tray("dish_bus")
        time.sleep(3.0)

        self.mission_phase = "TASK 5B: BUSSING RETURN TO KITCHEN SANITIZING MAT"
        self.set_led("TRANSIT")
        self.clear_costmaps()
        self.send_dock_cmd("kitchen")
        self.wait_for_arrival("kitchen", timeout_s=540.0)
        self.play_cue("chime")
        self.return_dish_to_kitchen("dish_bus")
        self.announce("HAPPY", "Cleared tableware delivered to Kitchen Return Bay.")
        time.sleep(3.0)

        # TASK 6: Closed-Loop Precision Docking & LiFePO4 Smart Recharge
        self.mission_phase = "TASK 6: PRECISION HOME CHARGING DOCK & LIFEPO4 RECHARGE"
        self.set_led("DOCKING")
        self.clear_costmaps()
        self.announce("GRATEFUL", "All dining & clearing tasks complete. Returning to Home Charging Station.")
        self.send_dock_cmd("dock")
        self.wait_for_arrival("dock", target_states=("DOCKED",), timeout_s=540.0)

        self.set_led("CHARGING")
        self.play_cue("arrival")
        self.mission_phase = "COMPLETE: DOCKED & CHARGING (6/6 TABLES SERVED + BUSSING + OBSTACLE AVOIDED)"
        self.announce("PEACEFUL", "Docked cleanly on Home Charging Pad. 24-volt LiFePO4 fast charging active.")
        self.mission_active = False

    def publish_status_and_markers(self):
        with self.state_lock:
            on_tray = [d.key for d in self.dishes.values() if d.location == "ON_TRAY"]
            served = [d.key for d in self.dishes.values() if d.location == "ON_TABLE" and d.key != "dish_bus"]
            phase = self.mission_phase

        m = String()
        m.data = json.dumps({
            "phase": phase,
            "on_tray_count": len(on_tray),
            "on_tray_items": on_tray,
            "served_count": len(served),
            "cart_obstacle_active": self.cart_present,
        })
        self.food_status_pub.publish(m)

        # RViz Kitchen Pass 3D Marker Label
        ma = MarkerArray()
        mk = Marker()
        mk.header.frame_id = "map"
        mk.header.stamp = self.get_clock().now().to_msg()
        mk.ns = "kitchen_pass"
        mk.id = 101
        mk.type = Marker.CUBE
        mk.action = Marker.ADD
        mk.pose.position.x = 0.85
        mk.pose.position.y = -2.35
        mk.pose.position.z = 0.43
        mk.pose.orientation.w = 1.0
        mk.scale.x = 1.48
        mk.scale.y = 0.58
        mk.scale.z = 0.85
        mk.color.r, mk.color.g, mk.color.b, mk.color.a = 0.0, 0.72, 0.90, 0.55
        ma.markers.append(mk)

        txt = Marker()
        txt.header.frame_id = "map"
        txt.header.stamp = mk.header.stamp
        txt.ns = "kitchen_pass"
        txt.id = 102
        txt.type = Marker.TEXT_VIEW_FACING
        txt.action = Marker.ADD
        txt.pose.position.x = 0.85
        txt.pose.position.y = -2.35
        txt.pose.position.z = 1.45
        txt.scale.z = 0.24
        txt.color.r, txt.color.g, txt.color.b, txt.color.a = 0.2, 0.95, 1.0, 1.0
        txt.text = f"KITCHEN PASS | TRAY: {len(on_tray)} | SERVED: {len(served)}/6"
        ma.markers.append(txt)
        self.marker_pub.publish(ma)


def main():
    rclpy.init()
    node = HotelFoodServiceDirector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node._stop_evt.set()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()

#!/usr/bin/env python3
# Commercial Hotel Serving Robot v2 — Autonomous 5-Floor Gazebo & ROS 2 Simulation
# Copyright (c) 2026 Naman Harshwal. All Rights Reserved.
# Lead Robotics, Software & Simulation Developer : Naman Harshwal <namanharshwal@gmail.com>
# Hardware, Mechanical Design & Roboroid Owner   : Rajkumar Rao
# License: Proprietary — All Rights Reserved (see LICENSE)
"""
Multi-Floor, Multipurpose Service & Mission Director for Grand Celeste Hotel v2.

Capabilities:
  - Full 5-Floor Autonomous Navigation across synchronized floor occupancy maps
  - Safe Elevator Boarding, Riding (F1 <-> F2 <-> F3 <-> F4 <-> F5), and Exit
  - Automatic Runtime Map Switching & Costmap Reset via /v2/multimap/switch
  - 50 Hz Z-Aware Gazebo Harmonic Dual-Tray Payload Tracking (moves trays up/down
    inside the glass elevator cab alongside the robot!)
  - Multi-Modal Hospitality Telemetry (LEDs, Audio Cues, Face Emotion, Voice TTS,
    Touch Confirm, and Live 3D RViz Multi-Floor MarkerArray HUD)
  - Full 5-Floor Shift:
      F2 Dining (Dock -> Kitchen -> Table 1 & VIP Table 4)
      -> Elev F2->F4 Room Service (Suite 402 Delivery, Suite 401 Bussing, F4 Pantry)
      -> Elev F4->F3 Conference Catering (Conference Hall A around Atrium)
      -> Elev F3->F5 Penthouse Hospitality (Sky Bar -> VIP Lounge -> Wellness Spa)
      -> Elev F5->F1 Lobby Concierge (Ground Bistro -> VIP Suite 101 -> Reception)
      -> Elev F1->F2 Return & Home Charging Dock
"""

from dataclasses import dataclass
import json
import math
import os
import threading
import time
from typing import Dict, Optional, Tuple

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist
import gz.transport13
from gz.msgs10 import boolean_pb2, entity_factory_pb2, entity_pb2, pose_v_pb2
from nav2_msgs.action import NavigateToPose
from nav2_msgs.srv import ClearEntireCostmap
from nav_msgs.msg import Odometry
import rclpy
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from std_msgs.msg import Bool, String
from visualization_msgs.msg import Marker, MarkerArray


from ament_index_python.packages import get_package_share_directory

WORLD_NAME = "grand_luxury_hotel_v2_world"
DEFAULT_DEST_JSON = os.path.join(
    get_package_share_directory("nammy_gazebo"),
    "maps",
    "v2",
    "multifloor_destinations_v2.json",
)

TRAY_X = 0.3215
LOWER_TRAY_Z = 0.7812
UPPER_TRAY_Z = 1.0620

TRAY_SLOTS = {
    "upper_left": (TRAY_X, 0.118, UPPER_TRAY_Z, 0.0),
    "upper_right": (TRAY_X, -0.118, UPPER_TRAY_Z, 0.0),
    "upper_center": (TRAY_X, 0.000, UPPER_TRAY_Z, 0.0),
    "lower_left": (TRAY_X, 0.118, LOWER_TRAY_Z, 0.0),
    "lower_right": (TRAY_X, -0.118, LOWER_TRAY_Z, 0.0),
    "lower_center": (TRAY_X, 0.000, LOWER_TRAY_Z, 0.0),
}

# Verified non-overlapping tabletop spots inside grand_luxury_hotel_v2.sdf across Floors 1..5
V2_DISH_ITEMS = {
    "v2_dish_f2_t1": {
        "model": "order_t1_steak_feast",
        "label": "F2 T1 Steak Feast",
        "pickup_pose": (-2.22, 7.62, 4.491, 0.0),  # F2 Kitchen Pass
        "tray_slot": "upper_left",
        "drop_pose": (2.96, 5.20, 4.646, 0.0),  # F2 Table 1
    },
    "v2_dish_f2_t4": {
        "model": "order_t4_vip_cloche",
        "label": "F2 T4 VIP Silver Cloche",
        "pickup_pose": (-2.46, 7.62, 4.491, 0.0),  # F2 Kitchen Pass
        "tray_slot": "upper_right",
        "drop_pose": (0.00, 0.72, 4.286, 0.0),  # F2 VIP Table 4
    },
    "v2_room_402": {
        "model": "order_t2_coffee_pastry",
        "label": "F4 Suite 402 Espresso & Croissant",
        "pickup_pose": (-2.22, 7.18, 4.491, 0.0),  # F2 Kitchen Pass
        "tray_slot": "lower_left",
        "drop_pose": (6.05, 5.82, 11.400, -1.57),  # F4 Suite 402 Cafe Table (z=10.625+0.775)
    },
    "v2_conf_f3": {
        "model": "order_t3_bagel_brunch",
        "label": "F3 Boardroom Brunch Set",
        "pickup_pose": (-0.28, 15.60, 11.491, 0.0),  # F4 Pantry Counter (z=10.625+0.865)
        "tray_slot": "upper_center",
        "drop_pose": (3.00, 12.78, 8.140, 0.0),  # F3 Executive Conference Table (z=7.125+1.015)
    },
    "v2_buss_401": {
        "model": "bussing_cleared_stack",
        "label": "F4 Suite 401 Cleared Dishes",
        "pickup_pose": (-5.18, 5.85, 11.400, 0.25),  # Starts on Suite 401 Table
        "tray_slot": "lower_center",
        "drop_pose": (0.28, 15.60, 11.491, 0.0),  # F4 Pantry Counter return spot
    },
    "v2_bar_f5": {
        "model": "order_t5_salad_carafe",
        "label": "F5 Skyline Lounge Aperitif",
        "pickup_pose": (1.05, 11.20, 15.230, 0.0),  # F5 Sky Bar Counter (z=14.125+1.105)
        "tray_slot": "lower_right",
        "drop_pose": (-6.20, 5.50, 14.775, 0.0),  # F5 VIP Lounge Marble Table (z=14.125+0.650)
    },
    "v2_suite_101": {
        "model": "order_t6_cake_refreshment",
        "label": "F1 Suite 101 Evening Gateau",
        "pickup_pose": (5.00, -6.00, 0.835, 0.0),  # F1 Bistro Table (placed at z=0.060 + 0.775)
        "tray_slot": "upper_left",
        "drop_pose": (13.00, 3.50, 0.835, 0.0),  # F1 Suite 101 Table (placed at z=0.060 + 0.775)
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
class V2DishState:
    key: str
    location: str  # "STAGED", "ON_TRAY", "DELIVERED"
    world_pose: Tuple[float, float, float, float]


class V2MultifloorServiceDirector(Node):
    def __init__(self):
        super().__init__("v2_multifloor_service_director")
        if not self.has_parameter("use_sim_time"):
            self.declare_parameter("use_sim_time", True)
        self.set_parameters([Parameter("use_sim_time", Parameter.Type.BOOL, True)])

        self.declare_parameter("auto_start", True)
        self.declare_parameter("initial_delay_sec", 5.0)
        self.declare_parameter("dest_file", DEFAULT_DEST_JSON)

        self.auto_start = bool(self.get_parameter("auto_start").value)
        self.initial_delay_sec = float(self.get_parameter("initial_delay_sec").value)
        dest_file = str(self.get_parameter("dest_file").value)

        with open(dest_file, "r", encoding="utf-8") as f:
            self.dest_cfg = json.load(f)

        self.cb_group = ReentrantCallbackGroup()
        self.lock = threading.Lock()

        self.current_floor = 2
        self.robot_status = "DOCKED"
        self.current_dest = "dock"
        self.mission_phase = "INITIALIZING MULTI-FLOOR HOTEL V2"
        self.mission_active = False
        self.odom_xy = (0.0, 0.0)

        self.elev_state = {}
        self.map_state = {"active_floor": 2, "busy": False, "seq": 0, "ok": True}
        self._cmd_seq = 0

        # Nav2 & Costmap ROS Interfaces
        self.nav_client = ActionClient(
            self, NavigateToPose, "navigate_to_pose", callback_group=self.cb_group
        )
        self.cli_clear_global = self.create_client(
            ClearEntireCostmap,
            "/global_costmap/clear_entirely_global_costmap",
            callback_group=self.cb_group,
        )
        self.cli_clear_local = self.create_client(
            ClearEntireCostmap,
            "/local_costmap/clear_entirely_local_costmap",
            callback_group=self.cb_group,
        )

        # Control Publishers
        self.pub_cmd_vel = self.create_publisher(Twist, "/cmd_vel", 10)
        self.pub_elev_cmd = self.create_publisher(String, "/v2/elevator/command", 10)
        self.pub_map_cmd = self.create_publisher(String, "/v2/multimap/switch", 10)
        self.pub_init_pose = self.create_publisher(PoseWithCovarianceStamped, "/initialpose", 10)

        # Compatibility Hospitality UI / Status Publishers
        self.pub_service_status = self.create_publisher(String, "/hotel_service/status", 10)
        self.pub_v2_status = self.create_publisher(String, "/v2/hotel/status", 10)
        self.pub_markers = self.create_publisher(MarkerArray, "/hotel_food/markers", 10)
        self.pub_led = self.create_publisher(String, "/nammy/led/command", 10)
        self.pub_audio_play = self.create_publisher(String, "/nammy/audio/play", 10)
        self.pub_audio_speak = self.create_publisher(String, "/nammy/audio/speak", 10)
        self.pub_face = self.create_publisher(String, "/nammy/robot_face/emotion", 10)
        self.pub_tts = self.create_publisher(String, "/nammy/tts/speech", 10)
        self.pub_touch = self.create_publisher(Bool, "/nammy/touch_button/raw", 10)

        # Subscribers
        self.sub_odom = self.create_subscription(
            Odometry, "/odometry/filtered", self._on_odom, 10, callback_group=self.cb_group
        )
        self.sub_elev = self.create_subscription(
            String, "/v2/elevator/state", self._on_elev_state, 10, callback_group=self.cb_group
        )
        self.sub_map = self.create_subscription(
            String, "/v2/multimap/status", self._on_map_state, 10, callback_group=self.cb_group
        )
        self.sub_cmd = self.create_subscription(
            String, "/v2/hotel/command", self._on_hotel_command, 10, callback_group=self.cb_group
        )

        # Gazebo live ground-truth Z-aware pose + tray tracking
        self.gz_pose_lock = threading.Lock()
        self.gz_robot_pos: Optional[Tuple[float, float, float]] = None
        self.gz_robot_quat: Tuple[float, float, float, float] = (1.0, 0.0, 0.0, 0.0)
        self.dishes: Dict[str, V2DishState] = {}
        self.spawned_done = False

        self.gz_node = gz.transport13.Node()
        self.gz_node.subscribe(
            pose_v_pb2.Pose_V,
            f"/world/{WORLD_NAME}/dynamic_pose/info",
            self._on_gz_pose,
        )

        self._stop_evt = threading.Event()
        threading.Thread(target=self._tray_pose_loop, daemon=True).start()
        self.create_timer(0.8, self._publish_status_and_markers, callback_group=self.cb_group)
        threading.Thread(target=self._startup_routine, daemon=True).start()

        self.get_logger().info(
            "V2MultifloorServiceDirector ready (5 Floors | Multi-Map | Glass Elevator | Z-Aware Trays)"
        )

    # ------------------------------------------------------------------
    # Callbacks & Gazebo Pose / Dish Spawn
    # ------------------------------------------------------------------
    def _on_odom(self, msg: Odometry):
        with self.lock:
            self.odom_xy = (float(msg.pose.pose.position.x), float(msg.pose.pose.position.y))

    def _on_elev_state(self, msg: String):
        try:
            data = json.loads(msg.data)
            with self.lock:
                self.elev_state = data
        except Exception:
            pass

    def _on_map_state(self, msg: String):
        try:
            data = json.loads(msg.data)
            with self.lock:
                self.map_state = data
        except Exception:
            pass

    def _on_hotel_command(self, msg: String):
        raw = msg.data.strip()
        if not raw:
            return
        low = raw.lower()
        if low == "start_full_service":
            if not self.mission_active:
                threading.Thread(target=self.execute_full_v2_shift, daemon=True).start()
            return
        if low.startswith("goto:") and not self.mission_active:
            st_key = raw.split(":", 1)[1].strip()
            if st_key in self.dest_cfg["stations"]:
                threading.Thread(
                    target=self._run_single_dispatch, args=(st_key,), daemon=True
                ).start()
            else:
                self.get_logger().warn(f"Unknown v2 station: '{st_key}'")
            return
        try:
            cmd = json.loads(raw)
            if cmd.get("action") == "goto" and cmd.get("station") in self.dest_cfg["stations"]:
                if not self.mission_active:
                    threading.Thread(
                        target=self._run_single_dispatch, args=(cmd["station"],), daemon=True
                    ).start()
        except Exception:
            pass

    def _on_gz_pose(self, msg: pose_v_pb2.Pose_V):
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

    def _spawn_model_uri(self, entity_name: str, model_uri: str, x: float, y: float, z: float, yaw: float) -> bool:
        req = entity_factory_pb2.EntityFactory()
        req.name = entity_name
        qw, qx, qy, qz = quat_from_yaw(yaw)
        req.pose.position.x = float(x)
        req.pose.position.y = float(y)
        req.pose.position.z = float(z)
        req.pose.orientation.w = qw
        req.pose.orientation.x = qx
        req.pose.orientation.y = qy
        req.pose.orientation.z = qz
        model_dir = model_uri.replace("model://", "")
        sdf_path = os.path.join(
            get_package_share_directory("nammy_gazebo"),
            "models",
            model_dir,
            "model.sdf",
        )
        with open(sdf_path, "r", encoding="utf-8") as f:
            req.sdf = f.read()
        ok, res = self.gz_node.request(
            f"/world/{WORLD_NAME}/create",
            req,
            entity_factory_pb2.EntityFactory,
            boolean_pb2.Boolean,
            2500,
        )
        return bool(ok and res.data)

    def _remove_model(self, entity_name: str):
        req = entity_pb2.Entity()
        req.name = entity_name
        req.type = entity_pb2.Entity.MODEL
        self.gz_node.request(
            f"/world/{WORLD_NAME}/remove",
            req,
            entity_pb2.Entity,
            boolean_pb2.Boolean,
            1500,
        )

    def _set_static_model_pose(self, entity_name: str, x: float, y: float, z: float, yaw: float):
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

    def _stage_initial_props(self):
        for _ in range(80):
            with self.gz_pose_lock:
                if self.gz_robot_pos is not None:
                    break
            time.sleep(0.25)
        for key, spec in V2_DISH_ITEMS.items():
            px, py, pz, pyaw = spec["pickup_pose"]
            if not self._spawn_model_uri(key, f"model://{spec['model']}", px, py, pz, pyaw):
                self._remove_model(key)
                self._spawn_model_uri(key, f"model://{spec['model']}", px, py, pz, pyaw)
            self.dishes[key] = V2DishState(key=key, location="STAGED", world_pose=(px, py, pz, pyaw))
        self.spawned_done = True

    def _tray_pose_loop(self):
        """50 Hz Z-aware Gazebo pose lock keeping carried items glued to Nammy's trays."""
        while not self._stop_evt.is_set() and rclpy.ok():
            with self.gz_pose_lock:
                rpos = self.gz_robot_pos
                rquat = self.gz_robot_quat
            if rpos is not None and self.spawned_done:
                with self.lock:
                    on_tray = [d for d in self.dishes.values() if d.location == "ON_TRAY"]
                if on_tray:
                    pv = pose_v_pb2.Pose_V()
                    rx, ry, rz = rpos
                    for d in on_tray:
                        lx, ly, lz, lyaw = TRAY_SLOTS[V2_DISH_ITEMS[d.key]["tray_slot"]]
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

    def _load_dish_to_tray(self, key: str):
        with self.lock:
            if key in self.dishes:
                self.dishes[key].location = "ON_TRAY"
        self.get_logger().info(f"[TRAY LOAD] {V2_DISH_ITEMS[key]['label']}")

    def _deliver_dish_to_station(self, key: str):
        px, py, pz, pyaw = V2_DISH_ITEMS[key]["drop_pose"]
        with self.lock:
            if key in self.dishes:
                self.dishes[key].location = "DELIVERED"
                self.dishes[key].world_pose = (px, py, pz, pyaw)
        time.sleep(0.08)
        self._set_static_model_pose(key, px, py, pz, pyaw)
        self.get_logger().info(
            f"[TRAY DROP] Placed '{V2_DISH_ITEMS[key]['label']}' @ ({px:.2f}, {py:.2f}, {pz:.3f})"
        )

    # ------------------------------------------------------------------
    # Multi-Modal UI Helpers
    # ------------------------------------------------------------------
    def _pub_str(self, pub, text: str):
        pub.publish(String(data=text))

    def _announce(self, led: str, emotion: str, cue: str, speech: str):
        self._pub_str(self.pub_led, led)
        if cue:
            self._pub_str(self.pub_audio_play, cue)
        self._pub_str(self.pub_face, emotion)
        self._pub_str(self.pub_tts, speech)
        self._pub_str(self.pub_audio_speak, speech)
        self.get_logger().info(f"[CONCIERGE · F{self.current_floor} · {emotion}] {speech}")

    def _touch_confirm(self):
        self.pub_touch.publish(Bool(data=True))
        time.sleep(0.22)
        self.pub_touch.publish(Bool(data=False))
        self._pub_str(self.pub_audio_play, "touch_confirm")

    # ------------------------------------------------------------------
    # Nav2 + Elevator + MultiMap Core Execution Primitives
    # ------------------------------------------------------------------
    def _clear_costmaps(self, settle_s: float = 0.5):
        for cli in (self.cli_clear_global, self.cli_clear_local):
            if cli.service_is_ready():
                fut = cli.call_async(ClearEntireCostmap.Request())
                t0 = time.monotonic()
                while rclpy.ok() and not fut.done() and (time.monotonic() - t0) < 3.0:
                    time.sleep(0.03)
        time.sleep(settle_s)

    def _stop_wheels(self):
        z = Twist()
        for _ in range(4):
            self.pub_cmd_vel.publish(z)
            time.sleep(0.05)

    @staticmethod
    def _wrap_angle(ang: float) -> float:
        return math.atan2(math.sin(ang), math.cos(ang))

    def _gz_robot_xy_yaw(self) -> Optional[Tuple[float, float, float]]:
        with self.gz_pose_lock:
            pos = self.gz_robot_pos
            q = self.gz_robot_quat
        if pos is None:
            return None
        qw, qx, qy, qz = q
        wyaw = math.atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz))
        return float(pos[0]), float(pos[1]), wyaw

    def _reseed_amcl_from_gz(self):
        pose = self._gz_robot_xy_yaw()
        if pose is None:
            return
        wx, wy, wyaw = pose
        mx = 8.0 - wy
        my = wx
        myaw = self._wrap_angle(wyaw + math.pi / 2.0)
        for _ in range(3):
            msg = PoseWithCovarianceStamped()
            now_ns = self.get_clock().now().nanoseconds
            if now_ns > 0:
                msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = "map"
            msg.pose.pose.position.x = float(mx)
            msg.pose.pose.position.y = float(my)
            qw, qx, qy, qz = quat_from_yaw(myaw)
            msg.pose.pose.orientation.w = qw
            msg.pose.pose.orientation.x = qx
            msg.pose.pose.orientation.y = qy
            msg.pose.pose.orientation.z = qz
            cov = [0.0] * 36
            cov[0] = 0.01
            cov[7] = 0.01
            cov[35] = 0.008
            msg.pose.covariance = cov
            self.pub_init_pose.publish(msg)
            time.sleep(0.12)
        self.get_logger().info(
            f"[AMCL RESEED] Ground-truth pose ({mx:.2f}, {my:.2f}, yaw={math.degrees(myaw):.1f}deg)"
        )

    def _align_or_cross_portal(
        self, target_wx: float, target_wy: float, target_wyaw: float, check_fn, mode: str, timeout_s: float = 22.0
    ) -> bool:
        t0 = self._sim_now()
        while rclpy.ok() and (self._sim_now() - t0) < timeout_s:
            pose = self._gz_robot_xy_yaw()
            if pose is None:
                time.sleep(0.05)
                continue
            wx, wy, wyaw = pose
            if check_fn(wx, wy, wyaw):
                self._stop_wheels()
                return True

            dx = target_wx - wx
            dy = target_wy - wy
            dist = math.hypot(dx, dy)
            tw = Twist()
            if dist > 0.16:
                ang_fwd = self._wrap_angle(math.atan2(dy, dx) - wyaw)
                ang_rev = self._wrap_angle(math.atan2(-dy, -dx) - wyaw)
                if mode == "inside" and abs(ang_rev) < 0.70:
                    tw.linear.x = -max(0.14, min(0.24, 0.45 * dist))
                    tw.angular.z = max(-0.45, min(0.45, 1.3 * ang_rev))
                elif abs(ang_fwd) < 0.65:
                    tw.linear.x = max(0.16, min(0.28, 0.50 * dist))
                    tw.angular.z = max(-0.45, min(0.45, 1.3 * ang_fwd))
                else:
                    tw.angular.z = 0.55 if ang_fwd >= 0.0 else -0.55
            else:
                yaw_err = self._wrap_angle(target_wyaw - wyaw)
                tw.angular.z = max(-0.55, min(0.55, 1.4 * yaw_err))
            self.pub_cmd_vel.publish(tw)
            time.sleep(0.05)
        self._stop_wheels()
        pose = self._gz_robot_xy_yaw()
        return bool(pose is not None and check_fn(*pose))

    def _sim_now(self) -> float:
        ns = self.get_clock().now().nanoseconds
        return ns * 1e-9 if ns > 0 else time.monotonic()

    def _sim_sleep(self, seconds: float):
        t0 = self._sim_now()
        while rclpy.ok() and (self._sim_now() - t0) < seconds:
            time.sleep(0.05)

    def _undock_gentle(self):
        with self.lock:
            self.robot_status = "UNDOCKING"
        tw = Twist()
        tw.linear.x = 0.20
        t0 = self._sim_now()
        while rclpy.ok() and (self._sim_now() - t0) < 2.2:
            self.pub_cmd_vel.publish(tw)
            time.sleep(0.05)
        self._stop_wheels()

    def _nav_to_pose(self, mx: float, my: float, myaw: float, label: str, timeout_s: float = 900.0, retries: int = 3) -> bool:
        if not self.nav_client.wait_for_server(timeout_sec=15.0):
            raise RuntimeError("Nav2 navigate_to_pose action server not ready")

        with self.lock:
            self.robot_status = "NAVIGATING"
            self.current_dest = label

        for attempt in range(1, retries + 1):
            if attempt > 1 and "elev" not in label:
                # Break any 180-deg symmetric costmap equilibrium with a clean in-place spin
                tw = Twist()
                tw.angular.z = 0.68 if (attempt % 2 == 0) else -0.68
                t_rot = self._sim_now()
                while rclpy.ok() and (self._sim_now() - t_rot) < 1.8:
                    self.pub_cmd_vel.publish(tw)
                    time.sleep(0.05)
                self._stop_wheels()
                self._clear_costmaps(0.5)

            goal = NavigateToPose.Goal()
            ps = PoseStamped()
            ps.header.frame_id = "map"
            now_ns = self.get_clock().now().nanoseconds
            if now_ns > 0:
                ps.header.stamp = self.get_clock().now().to_msg()
            ps.pose.position.x = float(mx)
            ps.pose.position.y = float(my)
            qw, qx, qy, qz = quat_from_yaw(myaw)
            ps.pose.orientation.w = qw
            ps.pose.orientation.x = qx
            ps.pose.orientation.y = qy
            ps.pose.orientation.z = qz
            goal.pose = ps

            self.get_logger().info(
                f"[NAV F{self.current_floor}] -> '{label}' ({mx:.2f}, {my:.2f}, yaw={math.degrees(myaw):.1f}deg) attempt {attempt}/{retries}"
            )
            send_fut = self.nav_client.send_goal_async(goal)
            t0 = time.monotonic()
            while rclpy.ok() and not send_fut.done() and (time.monotonic() - t0) < 15.0:
                time.sleep(0.04)
            if not send_fut.done():
                self.get_logger().warn(f"Send goal timed out for '{label}'")
                self._clear_costmaps(0.6)
                continue

            gh = send_fut.result()
            if gh is None or not gh.accepted:
                self.get_logger().warn(f"Goal rejected for '{label}'")
                self._clear_costmaps(0.8)
                continue

            res_fut = gh.get_result_async()
            deadline = time.monotonic() + timeout_s
            while rclpy.ok() and not res_fut.done() and time.monotonic() < deadline:
                time.sleep(0.10)

            if not res_fut.done():
                self.get_logger().warn(f"Goal timeout for '{label}', canceling...")
                gh.cancel_goal_async()
                self._clear_costmaps(0.8)
                continue

            status = res_fut.result().status
            if status == GoalStatus.STATUS_SUCCEEDED:
                self._stop_wheels()
                return True

            self.get_logger().warn(f"Nav2 finished with status={status} for '{label}', clearing costmaps & retrying...")
            self._clear_costmaps(1.0)

        return False

    def _call_elevator_and_wait(self, action: str, target_floor: int, timeout_s: float = 600.0):
        self._cmd_seq += 1
        seq = self._cmd_seq
        payload = {"action": action, "floor": int(target_floor), "seq": seq}
        self.pub_elev_cmd.publish(String(data=json.dumps(payload)))

        t0 = time.monotonic()
        saw_seq = False
        while rclpy.ok() and (time.monotonic() - t0) < timeout_s:
            with self.lock:
                st = dict(self.elev_state)
            if int(st.get("seq", -1)) == seq:
                saw_seq = True
                if not st.get("busy", True):
                    if action == "close_doors":
                        return
                    if st.get("doors_open_floor") == target_floor and st.get("current_floor") == target_floor:
                        return
            elif saw_seq and not st.get("busy", True):
                return
            time.sleep(0.10)
        raise RuntimeError(f"Elevator timeout on '{action}' -> Floor {target_floor}")

    def _switch_floor_map_and_wait(self, target_floor: int, portal_pose: dict, timeout_s: float = 120.0):
        self._cmd_seq += 1
        seq = self._cmd_seq
        payload = {
            "floor": int(target_floor),
            "x": float(portal_pose["x"]),
            "y": float(portal_pose["y"]),
            "yaw": float(portal_pose["yaw"]),
            "seq": seq,
        }
        self.pub_map_cmd.publish(String(data=json.dumps(payload)))

        t0 = time.monotonic()
        while rclpy.ok() and (time.monotonic() - t0) < timeout_s:
            with self.lock:
                ms = dict(self.map_state)
            if int(ms.get("seq", -1)) == seq and not ms.get("busy", True):
                if not ms.get("ok", False):
                    raise RuntimeError(f"MultiMap switch failed: {ms.get('error')}")
                self.current_floor = int(target_floor)
                return
            time.sleep(0.10)
        raise RuntimeError(f"MultiMap timeout switching to Floor {target_floor}")

    def navigate_multifloor_to(self, station_key: str) -> bool:
        st = self.dest_cfg["stations"][station_key]
        target_floor = int(st["floor"])
        self.get_logger().info(
            f"[DISPATCH] '{station_key}' ({st['label']}) on Floor {target_floor} (currently Floor {self.current_floor})"
        )

        if target_floor != self.current_floor:
            src_portal = self.dest_cfg["elevator_portals"][str(self.current_floor)]
            dst_portal = self.dest_cfg["elevator_portals"][str(target_floor)]

            # 1. Drive to elevator landing wait spot on current floor
            self.mission_phase = f"F{self.current_floor} -> ELEVATOR LOBBY"
            self._clear_costmaps(0.4)
            if not self._nav_to_pose(
                src_portal["wait"]["x"],
                src_portal["wait"]["y"],
                src_portal["wait"]["yaw"],
                f"f{self.current_floor}_elev_wait",
            ):
                return False

            # 2. Call elevator & open doors on current floor
            self.mission_phase = f"SUMMONING PANORAMIC LIFT TO FLOOR {self.current_floor}"
            self._announce(
                "STANDBY",
                "CURIOUS",
                "chime",
                f"Summoning panoramic glass elevator to Floor {self.current_floor} for transit to Floor {target_floor}.",
            )
            self._call_elevator_and_wait("call_and_open", self.current_floor)
            self._clear_costmaps(0.8)  # Laser clears open doorway into elevator cab

            # 3. Board cab and turn to face doorway North (+Y world -> pi in map)
            self.mission_phase = f"BOARDING ELEVATOR AT FLOOR {self.current_floor}"
            boarded = self._nav_to_pose(
                src_portal["inside"]["x"],
                src_portal["inside"]["y"],
                src_portal["inside"]["yaw"],
                f"f{self.current_floor}_elev_inside",
            )
            # Verify Gazebo ground-truth cab occupancy before ever closing doors
            is_inside = lambda x, y, a: y <= -13.05 and abs(x) <= 0.42 and abs(self._wrap_angle(a - math.pi / 2.0)) <= 0.35
            pose = self._gz_robot_xy_yaw()
            if pose is not None and not is_inside(*pose):
                self.get_logger().warn(
                    f"[PORTAL GUARD F{self.current_floor}] Aligning cab boarding from wy={pose[1]:.2f} before closing doors..."
                )
                boarded = self._align_or_cross_portal(0.0, -13.48, math.pi / 2.0, is_inside, "inside", timeout_s=24.0)
            if not boarded:
                return False
            self._stop_wheels()
            time.sleep(0.4)

            # 4. Close doors & ride elevator smoothly to target_floor
            self.mission_phase = f"ELEVATOR TRANSIT: FLOOR {self.current_floor} -> FLOOR {target_floor}"
            self._announce(
                "TRANSIT",
                "HAPPY",
                "ready",
                f"Elevator doors closing. Ascending or descending smoothly to Floor {target_floor}.",
            )
            self._call_elevator_and_wait("ride_to", target_floor, timeout_s=600.0)

            # 5. Hot-swap ROS 2 /map + reset AMCL pose + clear costmaps inside cab
            self.mission_phase = f"LOADING FLOOR {target_floor} OCCUPANCY MAP & AMCL HANDOFF"
            self._switch_floor_map_and_wait(target_floor, dst_portal["inside"])
            self._clear_costmaps(0.8)
            self._sim_sleep(0.8)

            # 6. Exit cab onto target floor landing & verify clearance BEFORE closing doors
            self.mission_phase = f"EXITING ELEVATOR ON FLOOR {target_floor}"
            exited = self._nav_to_pose(
                dst_portal["exit"]["x"],
                dst_portal["exit"]["y"],
                dst_portal["exit"]["yaw"],
                f"f{target_floor}_elev_exit",
            )
            is_clear = lambda x, y, a: y >= -11.20 and abs(x) <= 0.70
            pose = self._gz_robot_xy_yaw()
            if (not exited) or (pose is not None and not is_clear(*pose)):
                cur_y = pose[1] if pose is not None else -13.5
                self.get_logger().warn(
                    f"[PORTAL GUARD F{target_floor}] Robot at wy={cur_y:.2f} (still inside/near doors); driving clear with doors OPEN!"
                )
                exited = self._align_or_cross_portal(0.0, -10.35, math.pi / 2.0, is_clear, "exit", timeout_s=26.0)
                if exited:
                    self._reseed_amcl_from_gz()
                    self._clear_costmaps(0.6)
            elif pose is not None:
                # Keep AMCL locked closely to Gazebo after threshold crossing
                self._reseed_amcl_from_gz()
                self._clear_costmaps(0.4)

            if not exited:
                return False

            # Close lift doors asynchronously ONLY once robot is verified clear of the doorway
            self._cmd_seq += 1
            self.pub_elev_cmd.publish(
                String(data=json.dumps({"action": "close_doors", "floor": target_floor, "seq": self._cmd_seq}))
            )
            time.sleep(0.5)

        # 7. Navigate to final destination on active floor
        self.mission_phase = f"F{target_floor} TRANSIT -> {st['label'].upper()}"
        self._pub_str(self.pub_led, "TRANSIT")
        ok = self._nav_to_pose(st["x"], st["y"], st["yaw"], station_key)
        if ok:
            with self.lock:
                self.robot_status = "DOCKED" if station_key == "dock" else "ARRIVED_AT_TABLE"
        return ok

    # ------------------------------------------------------------------
    # Full 5-Floor Hospitality Mission & Ad-hoc Dispatch
    # ------------------------------------------------------------------
    def _startup_routine(self):
        time.sleep(self.initial_delay_sec)
        self.get_logger().info("Waiting for Nav2, v2_elevator_controller, and v2_multimap_manager...")
        self.nav_client.wait_for_server(timeout_sec=90.0)
        while rclpy.ok():
            with self.lock:
                elev_ready = bool(self.elev_state.get("has_joint_states", False))
            if elev_ready:
                break
            time.sleep(0.25)

        self._stage_initial_props()
        self.mission_phase = "READY AT F2 HOME CHARGING DOCK"
        if self.auto_start:
            time.sleep(2.0)
            self.execute_full_v2_shift()

    def _run_single_dispatch(self, station_key: str):
        self.mission_active = True
        try:
            if self.current_dest == "dock" and self.robot_status == "DOCKED":
                self._undock_gentle()
                self._clear_costmaps(0.5)
            ok = self.navigate_multifloor_to(station_key)
            if ok:
                self._announce("DELIVERY_COMPLETE", "EXCITED", "arrival", f"Arrived cleanly at {station_key}!")
            else:
                self._announce("OBSTACLE_WAIT", "CONCERNED", "obstacle", f"Navigation incomplete for {station_key}.")
        finally:
            self.mission_active = False

    def _require_nav(self, station_key: str):
        if not self.navigate_multifloor_to(station_key):
            raise RuntimeError(f"Navigation failed to reach '{station_key}' on Floor {self.dest_cfg['stations'][station_key]['floor']}")

    def _serve_and_drop(self, station_key: str, dish_key: str, line: str):
        self._require_nav(station_key)
        self._announce("DELIVERY_COMPLETE", "EXCITED", "arrival", line)
        time.sleep(1.8)
        self._pub_str(self.pub_led, "GUEST_INTERACTION")
        self._touch_confirm()
        self._deliver_dish_to_station(dish_key)
        time.sleep(2.0)

    def execute_full_v2_shift(self):
        self.mission_active = True
        try:
            self.get_logger().info("=" * 72)
            self.get_logger().info("STARTING GRAND CELESTE V2 5-FLOOR AUTONOMOUS HOSPITALITY SHIFT")
            self.get_logger().info("=" * 72)

            # STEP 1: F2 Dock -> F2 Kitchen -> F2 Dining Table 1 & VIP Table 4
            self._announce("STANDBY", "GREETING", "ready", "Good evening! Starting Grand Celeste 5-floor autonomous service shift.")
            self._undock_gentle()
            self._clear_costmaps(0.5)

            self._require_nav("f2_kitchen")
            self._announce("GUEST_INTERACTION", "HAPPY", "chime", "Loading Floor 2 Dining orders and Floor 4 Royal Suite 402 Espresso tray.")
            for dk in ("v2_dish_f2_t1", "v2_dish_f2_t4", "v2_room_402"):
                self._load_dish_to_tray(dk)
                time.sleep(0.45)

            self._serve_and_drop("f2_table_1", "v2_dish_f2_t1", "Table 1 on Floor 2, your gourmet steak dinner is served!")
            self._serve_and_drop("f2_table_4", "v2_dish_f2_t4", "VIP Table 4, your signature silver cloche course is ready.")

            # STEP 2: Elevator F2 -> F4 (Suites Wing Room Service + Dish Bussing + F4 Pantry)
            self._serve_and_drop(
                "f4_suite_402",
                "v2_room_402",
                "Floor 4 Royal Suite 402 Room Service! Delivered espresso and croissant right to your suite table.",
            )

            self._require_nav("f4_suite_401")
            self._announce("GUEST_INTERACTION", "HELPFUL", "touch_confirm", "Floor 4 Suite 401 bussing pickup complete. Clearing tableware onto lower tray.")
            self._load_dish_to_tray("v2_buss_401")
            time.sleep(1.5)

            self._require_nav("f4_pantry")
            self._deliver_dish_to_station("v2_buss_401")
            self._announce("GUEST_INTERACTION", "HAPPY", "chime", "Offloaded cleared dishes at Floor 4 Pantry and picked up Conference Boardroom Brunch.")
            self._load_dish_to_tray("v2_conf_f3")
            time.sleep(1.5)

            # STEP 3: Elevator F4 -> F3 (Atrium Balcony -> Conference Hall A)
            self._serve_and_drop(
                "f3_conference_a",
                "v2_conf_f3",
                "Floor 3 Executive Conference Hall A, fresh gourmet brunch platters delivered to the boardroom table.",
            )

            # STEP 4: Elevator F3 -> F5 (Penthouse Sky Bar -> VIP Skyline Lounge -> Wellness Spa)
            self._require_nav("f5_sky_bar")
            self._announce("GUEST_INTERACTION", "HAPPY", "chime", "Penthouse Sky Bar on Floor 5: loading VIP aperitif tray for Skyline Lounge.")
            self._load_dish_to_tray("v2_bar_f5")
            time.sleep(1.5)

            self._serve_and_drop(
                "f5_lounge_nw",
                "v2_bar_f5",
                "Penthouse VIP Skyline Lounge, please enjoy your crafted aperitif.",
            )

            self._require_nav("f5_spa_reception")
            self._announce("DELIVERY_COMPLETE", "PEACEFUL", "arrival", "Wellness Spa Reception sync complete on Floor 5. Descending to Ground Lobby.")
            time.sleep(1.8)

            # STEP 5: Elevator F5 -> F1 (Ground Bistro -> VIP Suite 101 -> Lobby Concierge)
            self._require_nav("f1_bistro")
            self._announce("GUEST_INTERACTION", "HAPPY", "chime", "Ground Floor Bistro pickup for VIP Suite 101 evening gateau.")
            self._load_dish_to_tray("v2_suite_101")
            time.sleep(1.5)

            self._serve_and_drop(
                "f1_suite_101",
                "v2_suite_101",
                "VIP Suite 101 Room Service! Evening berry gateau and iced refreshment delivered.",
            )

            self._require_nav("f1_reception")
            self._announce("DELIVERY_COMPLETE", "GREETING", "arrival", "Lobby Concierge Desk check-in complete on Floor 1. Returning to Floor 2 Home Dock.")
            time.sleep(1.8)

            # STEP 6: Elevator F1 -> F2 -> Return & Dock
            self._require_nav("f2_kitchen")
            self._announce("HAPPY", "HAPPY", "chime", "Floor 2 Kitchen Debrief complete. Docking at Home Charging Station.")
            self._require_nav("dock")

            with self.lock:
                self.robot_status = "DOCKED"
            self.mission_phase = "COMPLETE: ALL 5 FLOORS SERVED (F2 -> F4 -> F3 -> F5 -> F1 -> F2 DOCK)"
            self._announce(
                "CHARGING",
                "PEACEFUL",
                "arrival",
                "Docked cleanly on Floor 2 Home Charging Pad. 5-floor shift complete with 100% autonomous navigation.",
            )
        except Exception as exc:
            self.get_logger().error(f"Multi-floor shift error: {exc}")
            self.mission_phase = f"ERROR: {exc}"
        finally:
            self.mission_active = False

    def _publish_status_and_markers(self):
        with self.lock:
            on_tray = [d.key for d in self.dishes.values() if d.location == "ON_TRAY"]
            deliv = [d.key for d in self.dishes.values() if d.location == "DELIVERED"]
            rx, ry = self.odom_xy
            fl = self.current_floor
            st = self.robot_status
            dst = self.current_dest
            phase = self.mission_phase
            elev = dict(self.elev_state)

        self.pub_service_status.publish(
            String(data=f"Status: {st} | Dest: {dst} | Floor: F{fl} | Pose: ({rx:.2f}, {ry:.2f})")
        )
        self.pub_v2_status.publish(
            String(
                data=json.dumps(
                    {
                        "floor": fl,
                        "status": st,
                        "dest": dst,
                        "phase": phase,
                        "on_tray": on_tray,
                        "delivered_count": len(deliv),
                        "elevator": elev,
                    }
                )
            )
        )

        # RViz HUD + Active Floor Destination Markers
        ma = MarkerArray()
        stamp = self.get_clock().now().to_msg()

        hud = Marker()
        hud.header.frame_id = "map"
        hud.header.stamp = stamp
        hud.ns = "v2_hud"
        hud.id = 1
        hud.type = Marker.TEXT_VIEW_FACING
        hud.action = Marker.ADD
        hud.pose.position.x = 12.00
        hud.pose.position.y = -9.50
        hud.pose.position.z = 2.80
        hud.scale.z = 0.28
        hud.color.r, hud.color.g, hud.color.b, hud.color.a = 0.15, 0.95, 1.0, 1.0
        hud.text = f"ACTIVE MAP: F{fl} | ELEV: F{elev.get('current_floor', '?')} ({elev.get('phase', 'idle')})\n{phase}"
        ma.markers.append(hud)

        mid = 10
        for skey, sinfo in self.dest_cfg["stations"].items():
            if int(sinfo["floor"]) != fl:
                continue
            mk = Marker()
            mk.header.frame_id = "map"
            mk.header.stamp = stamp
            mk.ns = "v2_stations"
            mk.id = mid
            mk.type = Marker.CYLINDER
            mk.action = Marker.ADD
            mk.pose.position.x = float(sinfo["x"])
            mk.pose.position.y = float(sinfo["y"])
            mk.pose.position.z = 0.05
            mk.pose.orientation.w = 1.0
            mk.scale.x = 0.55
            mk.scale.y = 0.55
            mk.scale.z = 0.04
            is_active = skey == dst
            mk.color.r = 1.0 if is_active else 0.1
            mk.color.g = 0.85 if is_active else 0.9
            mk.color.b = 0.1 if is_active else 0.5
            mk.color.a = 0.85
            ma.markers.append(mk)

            tx = Marker()
            tx.header.frame_id = "map"
            tx.header.stamp = stamp
            tx.ns = "v2_station_labels"
            tx.id = mid + 500
            tx.type = Marker.TEXT_VIEW_FACING
            tx.action = Marker.ADD
            tx.pose.position.x = float(sinfo["x"])
            tx.pose.position.y = float(sinfo["y"])
            tx.pose.position.z = 0.90
            tx.scale.z = 0.22
            tx.color.r, tx.color.g, tx.color.b, tx.color.a = 1.0, 1.0, 1.0, 0.95
            tx.text = f"{skey}"
            ma.markers.append(tx)
            mid += 1

        self.pub_markers.publish(ma)


def main(args=None):
    rclpy.init(args=args)
    node = V2MultifloorServiceDirector()
    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node._stop_evt.set()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()

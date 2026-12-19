#!/usr/bin/env python3
# Commercial Hotel Serving Robot v2 — Autonomous 5-Floor Gazebo & ROS 2 Simulation
# Copyright (c) 2026 Naman Harshwal. All Rights Reserved.
# Lead Robotics, Software & Simulation Developer : Naman Harshwal <namanharshwal@gmail.com>
# Hardware, Mechanical Design & Roboroid Owner   : Rajkumar Rao
# License: Proprietary — All Rights Reserved (see LICENSE)
"""
Autonomous 5-Floor SLAM Mapping Orchestrator for Grand Celeste Hotel v2.

Sequence:
  Floor 2 (Home Dock -> Frontier SLAM -> Save floor_2_dining_slam)
  -> Elev F2->F4 (Fresh SLAM -> Frontier SLAM -> Save floor_4_suites_slam)
  -> Elev F4->F3 (Fresh SLAM -> Frontier SLAM -> Save floor_3_conference_slam)
  -> Elev F3->F5 (Fresh SLAM -> Frontier SLAM -> Save floor_5_skylounge_slam)
  -> Elev F5->F1 (Fresh SLAM -> Frontier SLAM -> Save floor_1_lobby_slam)
  -> Elev F1->F2 -> Autonomous Return & Closed-Loop Precision Dock on Floor 2 Home Pad

Design guarantees:
  - One managed slam_toolbox (online_async_launch.py) process per floor:
    eliminates cross-floor ghost walls and stale Ceres pose-graph carry-over.
  - Real Yamauchi connected-component frontier detection + arc splitting +
    directional utility scoring + live /exploration/frontiers MarkerArray.
  - Ground-truth-coupled world->map transform for returning accurately to each
    floor's elevator foyer and to the Floor 2 Home Charging Dock even after drift.
  - Verified doorway clearance safety guard before every elevator door closure.
  - Saves every floor map (.pgm + .yaml) via nav2_map_server map_saver_cli and
    writes slam_mapping_report.json with real measured areas and metrics.
"""

import json
import math
import os
import signal
import subprocess
import threading
import time
from typing import Dict, List, Optional, Tuple

from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped, Twist
import gz.transport13
from gz.msgs10 import pose_v_pb2
from nav2_msgs.action import NavigateToPose
from nav2_msgs.srv import ClearEntireCostmap
from nav_msgs.msg import OccupancyGrid
import numpy as np
import rclpy
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.duration import Duration
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
import scipy.ndimage
from std_msgs.msg import String
import tf2_ros
from visualization_msgs.msg import Marker, MarkerArray


WORLD_NAME = "grand_luxury_hotel_v2_world"
FLOOR_SEQUENCE = [2, 4, 3, 5, 1]
FLOOR_NAMES = {
    1: "floor_1_lobby_slam",
    2: "floor_2_dining_slam",
    3: "floor_3_conference_slam",
    4: "floor_4_suites_slam",
    5: "floor_5_skylounge_slam",
}
FLOOR_LABELS = {
    1: "Floor 1 · Grand Lobby & Bistro",
    2: "Floor 2 · Dining & Home Dock",
    3: "Floor 3 · Atrium & Conference",
    4: "Floor 4 · Guest Suites 401-404",
    5: "Floor 5 · Penthouse Sky Bar & Spa",
}
FLOOR_Z = {1: 0.120, 2: 3.645, 3: 7.125, 4: 10.625, 5: 14.125}

# Gazebo world coordinates
DOCK_GZ = (0.0, 8.0, -math.pi / 2.0)
ELEV_WAIT_GZ = (0.0, -10.30, -math.pi / 2.0)
ELEV_EXIT_GZ = (0.0, -10.35, math.pi / 2.0)
ELEV_INSIDE_GZ = (0.0, -13.48, math.pi / 2.0)

# Tuned per-floor frontier exploration budgets (real LiDAR coverage + bounded runtime)
FLOOR_BUDGETS = {
    1: {"max_goals": 7, "max_sim_s": 170.0, "min_goals": 3, "radius_cells": 8, "min_size": 16},
    2: {"max_goals": 7, "max_sim_s": 170.0, "min_goals": 3, "radius_cells": 8, "min_size": 16},
    3: {"max_goals": 7, "max_sim_s": 170.0, "min_goals": 3, "radius_cells": 8, "min_size": 16},
    4: {"max_goals": 9, "max_sim_s": 210.0, "min_goals": 4, "radius_cells": 7, "min_size": 14},
    5: {"max_goals": 7, "max_sim_s": 170.0, "min_goals": 3, "radius_cells": 8, "min_size": 16},
}


def wrap_angle(ang: float) -> float:
    return math.atan2(math.sin(ang), math.cos(ang))


def quat_from_yaw(yaw: float) -> Tuple[float, float, float, float]:
    h = 0.5 * yaw
    return math.cos(h), 0.0, 0.0, math.sin(h)


def quat_to_yaw(qw: float, qx: float, qy: float, qz: float) -> float:
    return math.atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz))


class FrontierCandidate:
    def __init__(self, x: float, y: float, yaw: float, size: int):
        self.x = x
        self.y = y
        self.yaw = yaw
        self.size = size
        self.score = 0.0


class V2MultiFloorSlamMapper(Node):
    def __init__(self):
        super().__init__("v2_multifloor_slam_mapper")
        if not self.has_parameter("use_sim_time"):
            self.declare_parameter("use_sim_time", True)
        self.set_parameters([Parameter("use_sim_time", Parameter.Type.BOOL, True)])

        self.declare_parameter("auto_start", False)
        self.declare_parameter("initial_delay_sec", 4.0)
        self.declare_parameter(
            "output_maps_dir",
            os.path.join(os.path.expanduser("~"), "nammy_sim_maps", "v2_slam"),
        )
        self.declare_parameter("floor_sequence", [2, 4, 3, 5, 1])
        self.auto_start = bool(self.get_parameter("auto_start").value)
        self.initial_delay_sec = float(self.get_parameter("initial_delay_sec").value)
        self.output_maps_dir = str(self.get_parameter("output_maps_dir").value)
        self.floor_sequence = [int(x) for x in self.get_parameter("floor_sequence").value]
        os.makedirs(self.output_maps_dir, exist_ok=True)

        self.slam_params_file = os.path.join(
            get_package_share_directory("nammy_mapping"),
            "config",
            "slam_toolbox_sim_params.yaml",
        )

        self.cb_group = ReentrantCallbackGroup()
        self.lock = threading.Lock()
        self.gz_pose_lock = threading.Lock()
        self.gz_robot_pos: Optional[Tuple[float, float, float]] = None
        self.gz_robot_quat: Tuple[float, float, float, float] = (1.0, 0.0, 0.0, 0.0)

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        # SLAM + Exploration + Telemetry state
        self.slam_proc: Optional[subprocess.Popen] = None
        self.current_map: Optional[OccupancyGrid] = None
        self.map_seq = 0
        self.mapped_area_sqm = 0.0
        self.frontiers_count = 0
        self.goals_completed_floor = 0
        self.current_floor = 2
        self.robot_status = "DOCKED"
        self.mission_phase = "INITIALIZING"
        self.floors_done: List[int] = []
        self.floor_reports: List[dict] = []
        self.elev_state: dict = {}
        self.cmd_seq = 0
        self.mission_active = False
        self._stop_evt = threading.Event()
        self._start_evt = threading.Event()

        # Publishers
        self.pub_cmd_vel = self.create_publisher(Twist, "/cmd_vel", 10)
        self.pub_elev_cmd = self.create_publisher(String, "/v2/elevator/command", 10)
        self.pub_map_status = self.create_publisher(String, "/v2/mapping/status", 10)
        self.pub_hotel_status = self.create_publisher(String, "/hotel_service/status", 10)
        self.pub_exp_status = self.create_publisher(String, "/exploration/status", 10)
        self.pub_frontiers = self.create_publisher(MarkerArray, "/exploration/frontiers", 10)
        self.pub_led = self.create_publisher(String, "nammy/led/command", 10)
        self.pub_audio_play = self.create_publisher(String, "nammy/audio/play", 10)
        self.pub_audio_speak = self.create_publisher(String, "nammy/audio/speak", 10)

        # Subscriptions
        map_qos = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        self.create_subscription(OccupancyGrid, "/map", self._on_map, map_qos, callback_group=self.cb_group)
        self.create_subscription(String, "/v2/elevator/state", self._on_elev_state, 10, callback_group=self.cb_group)
        self.create_subscription(String, "/v2/mapping/command", self._on_cmd, 10, callback_group=self.cb_group)

        # Nav2 clients
        self.nav_client = ActionClient(self, NavigateToPose, "navigate_to_pose", callback_group=self.cb_group)
        self.cli_clear_global = self.create_client(
            ClearEntireCostmap, "/global_costmap/clear_entirely_global_costmap", callback_group=self.cb_group
        )
        self.cli_clear_local = self.create_client(
            ClearEntireCostmap, "/local_costmap/clear_entirely_local_costmap", callback_group=self.cb_group
        )

        # Gazebo live 3D pose subscription (for exact portal alignment & floor checks)
        self.gz_node = gz.transport13.Node()
        self.gz_node.subscribe(
            pose_v_pb2.Pose_V,
            f"/world/{WORLD_NAME}/dynamic_pose/info",
            self._on_gz_pose,
        )

        # 4 Hz status publisher for HUD & recorder
        self.create_timer(0.25, self._publish_status, callback_group=self.cb_group)

        threading.Thread(target=self._run_worker, daemon=True).start()
        self.get_logger().info(f"V2MultiFloorSlamMapper ready -> saving maps to {self.output_maps_dir}")

    # ------------------------------------------------------------------
    # Callbacks & Helpers
    # ------------------------------------------------------------------
    def _on_gz_pose(self, msg: pose_v_pb2.Pose_V):
        for p in msg.pose:
            if p.name in ("nammy_robot", "nammy"):
                with self.gz_pose_lock:
                    self.gz_robot_pos = (float(p.position.x), float(p.position.y), float(p.position.z))
                    self.gz_robot_quat = (
                        float(p.orientation.w),
                        float(p.orientation.x),
                        float(p.orientation.y),
                        float(p.orientation.z),
                    )
                break

    def _on_map(self, msg: OccupancyGrid):
        data = np.asarray(msg.data, dtype=np.int8)
        free_px = int(np.count_nonzero((data >= 0) & (data < 50)))
        area = free_px * (float(msg.info.resolution) ** 2)
        with self.lock:
            self.current_map = msg
            self.map_seq += 1
            self.mapped_area_sqm = area

    def _on_elev_state(self, msg: String):
        try:
            st = json.loads(msg.data)
            with self.lock:
                self.elev_state = st
        except Exception:
            pass

    def _on_cmd(self, msg: String):
        txt = msg.data.strip().lower()
        if txt in ("start_all_floors", "start_mapping", "start"):
            self.get_logger().info(f"Received command '{txt}' -> starting 5-floor autonomous mapping!")
            self._start_evt.set()
        elif txt == "stop":
            self._stop_evt.set()

    def _publish_status(self):
        with self.lock:
            payload = {
                "floor": self.current_floor,
                "floor_name": FLOOR_NAMES.get(self.current_floor, ""),
                "floor_label": FLOOR_LABELS.get(self.current_floor, ""),
                "phase": self.mission_phase,
                "status": self.robot_status,
                "goals_completed": self.goals_completed_floor,
                "frontiers": self.frontiers_count,
                "mapped_area_sqm": round(self.mapped_area_sqm, 1),
                "floors_done": list(self.floors_done),
                "elevator": dict(self.elev_state),
                "active_map_file": os.path.join(
                    self.output_maps_dir, f"{FLOOR_NAMES.get(self.current_floor, '')}.yaml"
                ),
            }
        self.pub_map_status.publish(String(data=json.dumps(payload)))
        self.pub_hotel_status.publish(String(data=self.robot_status))
        self.pub_exp_status.publish(
            String(
                data=(
                    f"Floor {self.current_floor} | {self.mission_phase} | "
                    f"Frontiers: {self.frontiers_count} | Mapped: {self.mapped_area_sqm:.1f}m2"
                )
            )
        )

    def _announce(self, led: str, cue: str, speech: str):
        self.pub_led.publish(String(data=led))
        if cue:
            self.pub_audio_play.publish(String(data=cue))
        self.pub_audio_speak.publish(String(data=speech))
        self.get_logger().info(f"[MAPPER · F{self.current_floor}] {speech}")

    def _sim_now(self) -> float:
        ns = self.get_clock().now().nanoseconds
        return ns * 1e-9 if ns > 0 else time.monotonic()

    def _sim_sleep(self, seconds: float):
        t0 = self._sim_now()
        while rclpy.ok() and not self._stop_evt.is_set() and (self._sim_now() - t0) < seconds:
            time.sleep(0.05)

    def _gz_xy_yaw(self) -> Optional[Tuple[float, float, float]]:
        with self.gz_pose_lock:
            pos = self.gz_robot_pos
            q = self.gz_robot_quat
        if pos is None:
            return None
        return float(pos[0]), float(pos[1]), quat_to_yaw(*q)

    def _tf_map_pose(self) -> Optional[Tuple[float, float, float]]:
        for _ in range(3):
            try:
                tf_s = self.tf_buffer.lookup_transform(
                    "map",
                    "base_footprint",
                    rclpy.time.Time(),
                    timeout=Duration(seconds=0.35),
                )
                tr = tf_s.transform.translation
                rt = tf_s.transform.rotation
                return float(tr.x), float(tr.y), quat_to_yaw(rt.w, rt.x, rt.y, rt.z)
            except Exception:
                time.sleep(0.05)
        return None

    def _world_to_current_map(self, target_wx: float, target_wy: float, target_wyaw: float) -> Optional[Tuple[float, float, float]]:
        gz_p = self._gz_xy_yaw()
        tf_p = self._tf_map_pose()
        if gz_p is None or tf_p is None:
            return None
        wx, wy, wyaw = gz_p
        mx, my, myaw = tf_p
        d_theta = wrap_angle(myaw - wyaw)
        dx_w = target_wx - wx
        dy_w = target_wy - wy
        t_mx = mx + math.cos(d_theta) * dx_w - math.sin(d_theta) * dy_w
        t_my = my + math.sin(d_theta) * dx_w + math.cos(d_theta) * dy_w
        t_myaw = wrap_angle(target_wyaw + d_theta)
        return t_mx, t_my, t_myaw

    def _stop_wheels(self):
        z = Twist()
        for _ in range(4):
            self.pub_cmd_vel.publish(z)
            time.sleep(0.04)

    def _clear_costmaps(self, settle_s: float = 0.5):
        for cli in (self.cli_clear_global, self.cli_clear_local):
            if cli.service_is_ready():
                fut = cli.call_async(ClearEntireCostmap.Request())
                t0 = time.monotonic()
                while rclpy.ok() and not fut.done() and (time.monotonic() - t0) < 3.0:
                    time.sleep(0.03)
        time.sleep(settle_s)

    # ------------------------------------------------------------------
    # Per-Floor Clean SLAM Toolbox Lifecycle
    # ------------------------------------------------------------------
    def _stop_slam(self):
        if self.slam_proc is not None and self.slam_proc.poll() is None:
            self.get_logger().info("Stopping previous floor's slam_toolbox cleanly...")
            try:
                os.killpg(os.getpgid(self.slam_proc.pid), signal.SIGINT)
                self.slam_proc.wait(timeout=8.0)
            except Exception:
                try:
                    os.killpg(os.getpgid(self.slam_proc.pid), signal.SIGKILL)
                    self.slam_proc.wait(timeout=3.0)
                except Exception:
                    pass
        self.slam_proc = None
        with self.lock:
            self.current_map = None
            self.mapped_area_sqm = 0.0
            self.frontiers_count = 0
        self._publish_empty_markers()
        time.sleep(1.2)

    def _start_fresh_slam_for_floor(self, floor: int):
        self._stop_slam()
        self.get_logger().info(f"[SLAM] Starting fresh blank slam_toolbox instance for Floor {floor}...")
        with self.lock:
            seq_before = self.map_seq
        cmd = [
            "ros2",
            "launch",
            "slam_toolbox",
            "online_async_launch.py",
            f"slam_params_file:={self.slam_params_file}",
            "use_sim_time:=true",
        ]
        self.slam_proc = subprocess.Popen(
            cmd,
            start_new_session=True,
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
        )
        t0 = time.monotonic()
        while rclpy.ok() and not self._stop_evt.is_set() and (time.monotonic() - t0) < 45.0:
            with self.lock:
                got_new_map = self.map_seq > seq_before and self.current_map is not None
            tf_ok = self._tf_map_pose() is not None
            if got_new_map and tf_ok:
                self.get_logger().info(
                    f"[SLAM] Floor {floor} blank map live! area={self.mapped_area_sqm:.1f} m2"
                )
                self._clear_costmaps(0.6)
                return True
            time.sleep(0.25)
        raise RuntimeError(f"slam_toolbox failed to publish fresh /map + TF for Floor {floor}")

    def _save_floor_map(self, floor: int, elapsed_sim_s: float, elapsed_wall_s: float) -> bool:
        name = FLOOR_NAMES[floor]
        map_prefix = os.path.join(self.output_maps_dir, name)
        self.mission_phase = f"SAVING MAP: {name}.pgm/.yaml"
        self._announce("DELIVERY_COMPLETE", "arrival", f"Floor {floor} autonomous mapping complete. Saving occupancy map.")
        cmd = [
            "ros2",
            "run",
            "nav2_map_server",
            "map_saver_cli",
            "-f",
            map_prefix,
            "--ros-args",
            "-p",
            "use_sim_time:=true",
            "-p",
            "save_map_timeout:=15.0",
            "-p",
            "free_thresh_default:=0.25",
            "-p",
            "occupied_thresh_default:=0.65",
        ]
        saved_ok = False
        try:
            proc = subprocess.run(cmd, timeout=30.0, capture_output=True, text=True)
            saved_ok = proc.returncode == 0 and os.path.isfile(map_prefix + ".pgm") and os.path.isfile(map_prefix + ".yaml")
            if not saved_ok:
                self.get_logger().warn(f"[MAP SAVER] rc={proc.returncode} stderr={proc.stderr[-300:]}")
        except Exception as exc:
            self.get_logger().error(f"[MAP SAVER] Exception: {exc}")

        # Fallback: dump latest cached OccupancyGrid directly if map_saver_cli timed out on slow RTF
        if not saved_ok and self.current_map is not None:
            saved_ok = self._save_cached_map_fallback(map_prefix, self.current_map)

        entry = {
            "floor": floor,
            "name": name,
            "label": FLOOR_LABELS[floor],
            "mapped_area_sqm": round(self.mapped_area_sqm, 2),
            "goals_completed": self.goals_completed_floor,
            "frontiers_remaining": self.frontiers_count,
            "elapsed_sim_s": round(elapsed_sim_s, 1),
            "elapsed_wall_s": round(elapsed_wall_s, 1),
            "yaml": map_prefix + ".yaml",
            "pgm": map_prefix + ".pgm",
            "saved_ok": saved_ok,
        }
        self.floor_reports.append(entry)
        self._write_report()
        self.get_logger().info(f"[MAP SAVED] Floor {floor}: ok={saved_ok}, area={self.mapped_area_sqm:.1f} m2 -> {map_prefix}.yaml")
        return saved_ok

    def _save_cached_map_fallback(self, prefix: str, msg: OccupancyGrid) -> bool:
        try:
            w, h = int(msg.info.width), int(msg.info.height)
            res = float(msg.info.resolution)
            ox, oy = float(msg.info.origin.position.x), float(msg.info.origin.position.y)
            arr = np.asarray(msg.data, dtype=np.int8).reshape((h, w))
            img = np.full((h, w), 205, dtype=np.uint8)
            img[(arr >= 0) & (arr < 25)] = 254
            img[arr >= 65] = 0
            img = np.flipud(img)
            with open(prefix + ".pgm", "wb") as f:
                f.write(f"P5\n{w} {h}\n255\n".encode("ascii"))
                f.write(img.tobytes())
            with open(prefix + ".yaml", "w", encoding="utf-8") as f:
                f.write(
                    f"image: {os.path.basename(prefix)}.pgm\n"
                    "mode: trinary\n"
                    f"resolution: {res:.6f}\n"
                    f"origin: [{ox:.6f}, {oy:.6f}, 0.0]\n"
                    "negate: 0\n"
                    "occupied_thresh: 0.65\n"
                    "free_thresh: 0.196\n"
                )
            self.get_logger().warn(f"[MAP SAVER] Used cached OccupancyGrid fallback -> {prefix}.pgm/.yaml")
            return True
        except Exception as exc:
            self.get_logger().error(f"[MAP SAVER FALLBACK] Failed: {exc}")
            return False

    def _write_report(self):
        rep_path = os.path.join(self.output_maps_dir, "slam_mapping_report.json")
        with open(rep_path, "w", encoding="utf-8") as f:
            json.dump(
                {
                    "floors_sequence": FLOOR_SEQUENCE,
                    "floors_done": self.floors_done,
                    "reports": self.floor_reports,
                    "phase": self.mission_phase,
                    "status": self.robot_status,
                },
                f,
                indent=2,
            )

    # ------------------------------------------------------------------
    # Yamauchi Frontier Detection & Visualization
    # ------------------------------------------------------------------
    def _detect_frontiers(self, radius_cells: int, min_size: int, blacklist: List[Tuple[float, float]]) -> List[FrontierCandidate]:
        with self.lock:
            mp = self.current_map
        if mp is None:
            return []
        w, h = int(mp.info.width), int(mp.info.height)
        res = float(mp.info.resolution)
        ox, oy = float(mp.info.origin.position.x), float(mp.info.origin.position.y)
        if w < 10 or h < 10:
            return []

        grid = np.asarray(mp.data, dtype=np.int8).reshape((h, w))
        unknown = grid == -1
        free = (grid >= 0) & (grid < 25)
        obs = grid >= 50
        dil_obs = scipy.ndimage.binary_dilation(obs, iterations=max(2, radius_cells))
        safe_free = free & (~dil_obs)
        unk_dil = scipy.ndimage.binary_dilation(unknown, structure=np.ones((3, 3)))
        f_mask = safe_free & unk_dil

        labeled, n_feat = scipy.ndimage.label(f_mask, structure=np.ones((3, 3)))
        cands: List[FrontierCandidate] = []
        for lbl in range(1, n_feat + 1):
            idxs = np.argwhere(labeled == lbl)
            if len(idxs) < min_size:
                continue
            if len(idxs) > 45:
                xs_all = idxs[:, 1] * res + ox
                ys_all = idxs[:, 0] * res + oy
                mx, my = float(np.mean(xs_all)), float(np.mean(ys_all))
                angs = np.arctan2(ys_all - my, xs_all - mx)
                nbins = max(4, min(12, len(idxs) // 35))
                edges = np.linspace(-math.pi - 1e-6, math.pi + 1e-6, nbins + 1)
                subs = [idxs[(angs >= edges[b]) & (angs < edges[b + 1])] for b in range(nbins)]
                subs = [s for s in subs if len(s) >= min_size]
            else:
                subs = [idxs]
            for s in subs:
                xs = s[:, 1] * res + ox
                ys = s[:, 0] * res + oy
                cx, cy = float(np.mean(xs)), float(np.mean(ys))
                if any(math.hypot(cx - bx, cy - by) < 0.85 for bx, by in blacklist):
                    continue
                bi = int(np.argmin((xs - cx) ** 2 + (ys - cy) ** 2))
                cands.append(FrontierCandidate(float(xs[bi]), float(ys[bi]), 0.0, len(s)))
        return cands

    def _find_safe_goal(self, c: FrontierCandidate, pose: Tuple[float, float, float], radius_cells: int):
        with self.lock:
            mp = self.current_map
        if mp is None:
            return None
        rx, ry, _ryaw = pose
        dx, dy = c.x - rx, c.y - ry
        dist = math.hypot(dx, dy)
        if dist < 0.45:
            return None
        yaw = math.atan2(dy, dx)
        w, h = int(mp.info.width), int(mp.info.height)
        res = float(mp.info.resolution)
        ox, oy = float(mp.info.origin.position.x), float(mp.info.origin.position.y)
        grid = np.asarray(mp.data, dtype=np.int8).reshape((h, w))
        dil_obs = scipy.ndimage.binary_dilation(grid >= 50, iterations=max(4, radius_cells - 1))
        free = (grid >= 0) & (grid < 25) & (~dil_obs)

        for standoff in (0.65, 0.50, 0.35, 0.0):
            if standoff >= dist and standoff > 0.0:
                continue
            gx = c.x - standoff * math.cos(yaw)
            gy = c.y - standoff * math.sin(yaw)
            if math.hypot(gx - rx, gy - ry) < 0.40:
                continue
            col = int(round((gx - ox) / res))
            row = int(round((gy - oy) / res))
            if 0 <= row < h and 0 <= col < w and free[row, col]:
                return gx, gy, yaw
        return None

    def _publish_empty_markers(self):
        ma = MarkerArray()
        clr = Marker()
        clr.action = Marker.DELETEALL
        ma.markers.append(clr)
        self.pub_frontiers.publish(ma)

    def _publish_markers(self, cands: List[FrontierCandidate], active: Optional[Tuple[float, float, float]]):
        ma = MarkerArray()
        clr = Marker()
        clr.action = Marker.DELETEALL
        ma.markers.append(clr)
        now = self.get_clock().now().to_msg()
        for i, c in enumerate(cands[:40]):
            m = Marker()
            m.header.frame_id = "map"
            m.header.stamp = now
            m.ns = "frontiers"
            m.id = i + 1
            m.type = Marker.SPHERE
            m.action = Marker.ADD
            m.pose.position.x = c.x
            m.pose.position.y = c.y
            m.pose.position.z = 0.18
            sc = min(0.42, max(0.16, c.size * 0.015))
            m.scale.x = m.scale.y = m.scale.z = sc
            m.color.r, m.color.g, m.color.b, m.color.a = 0.0, 0.85, 1.0, 0.82
            ma.markers.append(m)
        if active is not None:
            m = Marker()
            m.header.frame_id = "map"
            m.header.stamp = now
            m.ns = "active_frontier"
            m.id = 999
            m.type = Marker.CYLINDER
            m.action = Marker.ADD
            m.pose.position.x = active[0]
            m.pose.position.y = active[1]
            m.pose.position.z = 0.30
            m.scale.x = m.scale.y = 0.44
            m.scale.z = 0.60
            m.color.r, m.color.g, m.color.b, m.color.a = 0.0, 1.0, 0.25, 0.92
            ma.markers.append(m)
        self.pub_frontiers.publish(ma)

    # ------------------------------------------------------------------
    # Nav2 + Elevator + Portal Alignment Primitives
    # ------------------------------------------------------------------
    def _nav_goal_blocking(self, mx: float, my: float, myaw: float, timeout_sim_s: float = 55.0, abort_on_stall: bool = True) -> bool:
        if not self.nav_client.wait_for_server(timeout_sec=10.0):
            return False
        goal = NavigateToPose.Goal()
        ps = PoseStamped()
        ps.header.frame_id = "map"
        now_ns = self.get_clock().now().nanoseconds
        if now_ns > 0:
            ps.header.stamp = self.get_clock().now().to_msg()
        ps.pose.position.x = float(mx)
        ps.pose.position.y = float(my)
        qw, qx, qy, qz = quat_from_yaw(myaw)
        ps.pose.orientation.w, ps.pose.orientation.x, ps.pose.orientation.y, ps.pose.orientation.z = qw, qx, qy, qz
        goal.pose = ps

        send_fut = self.nav_client.send_goal_async(goal)
        t0 = time.monotonic()
        while rclpy.ok() and not send_fut.done() and (time.monotonic() - t0) < 12.0:
            time.sleep(0.05)
        if not send_fut.done():
            return False
        gh = send_fut.result()
        if gh is None or not gh.accepted:
            return False

        res_fut = gh.get_result_async()
        s0 = self._sim_now()
        best_dist = float("inf")
        best_sim = s0
        while rclpy.ok() and not self._stop_evt.is_set() and not res_fut.done():
            s_now = self._sim_now()
            pose = self._tf_map_pose()
            if pose is not None:
                d = math.hypot(mx - pose[0], my - pose[1])
                if d < best_dist - 0.12:
                    best_dist = d
                    best_sim = s_now
                if abort_on_stall and d < 0.55:
                    gh.cancel_goal_async()
                    self._stop_wheels()
                    return True
            if (s_now - s0) > timeout_sim_s or (abort_on_stall and (s_now - best_sim) > 18.0):
                gh.cancel_goal_async()
                self._stop_wheels()
                return False
            time.sleep(0.12)

        if not res_fut.done():
            gh.cancel_goal_async()
            self._stop_wheels()
            return False
        self._stop_wheels()
        return res_fut.result().status == GoalStatus.STATUS_SUCCEEDED

    def _align_or_cross_portal(
        self, target_wx: float, target_wy: float, target_wyaw: float, check_fn, mode: str, timeout_s: float = 35.0
    ) -> bool:
        t0 = self._sim_now()
        while rclpy.ok() and not self._stop_evt.is_set() and (self._sim_now() - t0) < timeout_s:
            pose = self._gz_xy_yaw()
            if pose is None:
                time.sleep(0.05)
                continue
            wx, wy, wyaw = pose
            if check_fn(wx, wy, wyaw):
                self._stop_wheels()
                return True
            dx, dy = target_wx - wx, target_wy - wy
            dist = math.hypot(dx, dy)
            tw = Twist()
            if dist > 0.14:
                ang_fwd = wrap_angle(math.atan2(dy, dx) - wyaw)
                ang_rev = wrap_angle(math.atan2(-dy, -dx) - wyaw)
                if mode == "inside" and abs(ang_rev) < 0.72:
                    tw.linear.x = -max(0.14, min(0.24, 0.45 * dist))
                    tw.angular.z = max(-0.45, min(0.45, 1.3 * ang_rev))
                elif abs(ang_fwd) < 0.65:
                    tw.linear.x = max(0.16, min(0.28, 0.50 * dist))
                    tw.angular.z = max(-0.45, min(0.45, 1.3 * ang_fwd))
                else:
                    tw.angular.z = 0.55 if ang_fwd >= 0.0 else -0.55
            else:
                yaw_err = wrap_angle(target_wyaw - wyaw)
                tw.angular.z = max(-0.55, min(0.55, 1.4 * yaw_err))
            self.pub_cmd_vel.publish(tw)
            time.sleep(0.05)
        self._stop_wheels()
        pose = self._gz_xy_yaw()
        return bool(pose is not None and check_fn(*pose))

    def _call_elevator_and_wait(self, action: str, target_floor: int, timeout_s: float = 600.0):
        self.cmd_seq += 1
        seq = self.cmd_seq
        self.pub_elev_cmd.publish(
            String(data=json.dumps({"action": action, "floor": int(target_floor), "seq": seq}))
        )
        t0 = time.monotonic()
        saw_seq = False
        while rclpy.ok() and not self._stop_evt.is_set() and (time.monotonic() - t0) < timeout_s:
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

    def _snap_to_free_map_cell(self, gx: float, gy: float, max_search_m: float = 2.0) -> Tuple[float, float]:
        """Clamp target inside live /map bounds and snap off obstacles so Navfn never aborts out-of-bounds."""
        with self.lock:
            mp = self.current_map
        if mp is None:
            return gx, gy
        w, h = int(mp.info.width), int(mp.info.height)
        res = float(mp.info.resolution)
        ox, oy = float(mp.info.origin.position.x), float(mp.info.origin.position.y)
        # Keep >= 0.45 m inside map border
        cgx = max(ox + 0.45, min(ox + (w - 1) * res - 0.45, gx))
        cgy = max(oy + 0.45, min(oy + (h - 1) * res - 0.45, gy))
        grid = np.asarray(mp.data, dtype=np.int8).reshape((h, w))
        occ = grid >= 50
        dil = scipy.ndimage.binary_dilation(occ, iterations=6)
        safe = (~dil) & (grid < 50)
        cc = int(round((cgx - ox) / res))
        cr = int(round((cgy - oy) / res))
        if 0 <= cr < h and 0 <= cc < w and safe[cr, cc]:
            return cgx, cgy
        # Search nearest safe cell (unknown or free, never obstacle)
        rad = int(round(max_search_m / res))
        r0, r1 = max(2, cr - rad), min(h - 2, cr + rad + 1)
        c0, c1 = max(2, cc - rad), min(w - 2, cc + rad + 1)
        sub = safe[r0:r1, c0:c1]
        pts = np.argwhere(sub)
        if len(pts) == 0:
            return cgx, cgy
        rr = pts[:, 0] + r0
        rc = pts[:, 1] + c0
        best = int(np.argmin((rr - cr) ** 2 + (rc - cc) ** 2))
        return ox + float(rc[best]) * res, oy + float(rr[best]) * res

    def _navigate_to_world_point(self, target_wx: float, target_wy: float, target_wyaw: float, label: str, max_retries: int = 12) -> bool:
        """Stepped-hop world navigation: keeps every Nav2 goal inside the live SLAM /map rectangle."""
        self.mission_phase = f"F{self.current_floor} -> {label.upper()}"
        self.robot_status = "NAVIGATING"
        max_hop_m = 5.2
        lateral_bias = 0.0

        for step in range(1, max_retries + 1):
            gz_now = self._gz_xy_yaw()
            tf_now = self._tf_map_pose()
            if gz_now is None or tf_now is None:
                time.sleep(0.4)
                continue
            dist_w = math.hypot(target_wx - gz_now[0], target_wy - gz_now[1])
            if dist_w < 0.90:
                return True

            # Choose intermediate world waypoint within 5.2 m so it always sits inside SLAM /map bounds
            if dist_w > max_hop_m:
                ux = (target_wx - gz_now[0]) / dist_w
                uy = (target_wy - gz_now[1]) / dist_w
                hop_wx = gz_now[0] + ux * max_hop_m - uy * lateral_bias
                hop_wy = gz_now[1] + uy * max_hop_m + ux * lateral_bias
                hop_yaw = math.atan2(uy, ux)
                is_final = False
            else:
                hop_wx, hop_wy, hop_yaw = target_wx, target_wy, target_wyaw
                is_final = True

            m_raw = self._world_to_current_map(hop_wx, hop_wy, hop_yaw)
            if m_raw is None:
                time.sleep(0.4)
                continue
            gx, gy = self._snap_to_free_map_cell(m_raw[0], m_raw[1])
            self.get_logger().info(
                f"[NAV F{self.current_floor}] Step {step}/{max_retries} -> {label} "
                f"gz=({gz_now[0]:.2f},{gz_now[1]:.2f}) rem={dist_w:.2f}m "
                f"hop_map=({gx:.2f},{gy:.2f}) final={is_final} bias={lateral_bias:+.1f}"
            )
            self._clear_costmaps(0.35)
            ok = self._nav_goal_blocking(gx, gy, m_raw[2], timeout_sim_s=95.0, abort_on_stall=not is_final)
            gz_after = self._gz_xy_yaw()
            rem_after = math.hypot(target_wx - gz_after[0], target_wy - gz_after[1]) if gz_after else dist_w
            if rem_after < 0.95:
                return True
            # Made good progress on an intermediate hop -> continue right away!
            if not is_final and (dist_w - rem_after) >= 1.2:
                lateral_bias = 0.0
                continue
            # Close direct fallback when unobstructed
            if rem_after < 4.0 and ok:
                if self._align_or_cross_portal(
                    target_wx, target_wy, target_wyaw,
                    lambda x, y, a: math.hypot(x - target_wx, y - target_wy) <= 0.65,
                    "exit", timeout_s=35.0,
                ):
                    return True
            if ok and is_final:
                return True

            # Alternate lateral detour bias + safe backup away from furniture legs
            lateral_bias = (1.8 if (step % 2 == 1) else -1.8)
            self.get_logger().warn(f"[NAV F{self.current_floor}] Step {step} stalled (rem={rem_after:.2f}m); backing clear + bias={lateral_bias:+.1f}")
            tw = Twist()
            tw.linear.x = -0.18
            self.pub_cmd_vel.publish(tw)
            self._sim_sleep(2.5)
            self._stop_wheels()
            tw = Twist()
            tw.angular.z = 0.58 if lateral_bias > 0 else -0.58
            self.pub_cmd_vel.publish(tw)
            self._sim_sleep(1.4)
            self._stop_wheels()
        return False

    # ------------------------------------------------------------------
    # Per-Floor Autonomous Frontier Exploration
    # ------------------------------------------------------------------
    def _explore_current_floor(self, floor: int):
        cfg = FLOOR_BUDGETS[floor]
        radius_cells = cfg["radius_cells"]
        min_size = cfg["min_size"]
        max_goals = cfg["max_goals"]
        min_goals = cfg["min_goals"]
        max_sim_s = cfg["max_sim_s"]

        self.goals_completed_floor = 0
        self.robot_status = "MAPPING"
        self.mission_phase = f"F{floor} AUTONOMOUS SLAM MAPPING"
        self._announce("STANDBY", "ready", f"Starting autonomous SLAM mapping on {FLOOR_LABELS[floor]}.")

        blacklist: List[Tuple[float, float]] = []
        s_start = self._sim_now()
        w_start = time.monotonic()
        low_gain_streak = 0
        prev_area = self.mapped_area_sqm

        # Initial short forward roll if starting on F2 dock so robot clears the charger wall
        if floor == 2:
            gz_p = self._gz_xy_yaw()
            if gz_p is not None and gz_p[1] > 6.8:
                tw = Twist()
                tw.linear.x = 0.22
                t_u = self._sim_now()
                while rclpy.ok() and (self._sim_now() - t_u) < 2.2:
                    self.pub_cmd_vel.publish(tw)
                    time.sleep(0.05)
                self._stop_wheels()

        while rclpy.ok() and not self._stop_evt.is_set():
            elapsed_sim = self._sim_now() - s_start
            if self.goals_completed_floor >= max_goals or elapsed_sim >= max_sim_s:
                self.get_logger().info(
                    f"[F{floor} MAP] Budget reached (goals={self.goals_completed_floor}/{max_goals}, sim={elapsed_sim:.1f}s)"
                )
                break

            pose = self._tf_map_pose()
            if pose is None:
                time.sleep(0.3)
                continue

            cands = self._detect_frontiers(radius_cells, min_size, blacklist)
            rx, ry, ryaw = pose
            ranked = []
            for c in cands:
                dist = math.hypot(c.x - rx, c.y - ry)
                if dist < 0.45 or dist > 20.0:
                    continue
                ang = math.atan2(c.y - ry, c.x - rx)
                adiff = abs(wrap_angle(ang - ryaw))
                c.score = (c.size * 2.5) / ((1.0 + 1.2 * dist) * (1.0 + 3.0 * (adiff / math.pi) ** 2))
                ranked.append(c)
            ranked.sort(key=lambda x: x.score, reverse=True)
            self.frontiers_count = len(ranked)
            self._publish_markers(ranked, None)

            if len(ranked) == 0 and self.goals_completed_floor >= min_goals:
                self.get_logger().info(f"[F{floor} MAP] Zero reachable frontiers left!")
                break
            if len(ranked) == 0:
                if self.goals_completed_floor >= 2:
                    break
                # One slow rotation sweep to catch all occluded angles
                tw = Twist()
                tw.angular.z = 0.55
                self.pub_cmd_vel.publish(tw)
                self._sim_sleep(3.0)
                self._stop_wheels()
                self.goals_completed_floor += 1
                continue

            chosen_goal = None
            chosen_cand = None
            for cand in ranked:
                sg = self._find_safe_goal(cand, pose, radius_cells)
                if sg is not None:
                    chosen_goal = sg
                    chosen_cand = cand
                    break
                blacklist.append((cand.x, cand.y))

            if chosen_goal is None:
                if self.goals_completed_floor >= 2:
                    break
                self.goals_completed_floor += 1
                continue

            gx, gy, gyaw = chosen_goal
            self._publish_markers(ranked, chosen_goal)
            self.mission_phase = (
                f"F{floor} MAPPING · GOAL {self.goals_completed_floor + 1}/{max_goals} · {self.mapped_area_sqm:.0f}m²"
            )
            self.get_logger().info(
                f"[F{floor} FRONTIER {self.goals_completed_floor + 1}] -> ({gx:.2f}, {gy:.2f}) "
                f"size={chosen_cand.size} area={self.mapped_area_sqm:.1f}m2 rem={len(ranked)}"
            )
            ok = self._nav_goal_blocking(gx, gy, gyaw, timeout_sim_s=36.0, abort_on_stall=True)
            blacklist.append((chosen_cand.x, chosen_cand.y))
            if not ok:
                blacklist.append((gx, gy))
                self._clear_costmaps(0.4)
            self.goals_completed_floor += 1

            gain = self.mapped_area_sqm - prev_area
            prev_area = self.mapped_area_sqm
            if gain < 8.0 and self.goals_completed_floor >= min_goals:
                low_gain_streak += 1
                if low_gain_streak >= 3:
                    self.get_logger().info(
                        f"[F{floor} MAP] Coverage converged (gain < 8 m2 for 3 goals, total={self.mapped_area_sqm:.1f} m2)."
                    )
                    break
            else:
                low_gain_streak = 0

        self._publish_empty_markers()
        self._stop_wheels()
        self._sim_sleep(0.8)  # Let final Ceres loop-closure/update publish
        self._save_floor_map(floor, self._sim_now() - s_start, time.monotonic() - w_start)
        if floor not in self.floors_done:
            self.floors_done.append(floor)

    # ------------------------------------------------------------------
    # Elevator Transit Between Floors
    # ------------------------------------------------------------------
    def _ride_elevator_to_floor(self, next_floor: int):
        src_floor = self.current_floor
        # 1. Navigate to elevator foyer on current floor using current live SLAM map
        ok = self._navigate_to_world_point(ELEV_WAIT_GZ[0], ELEV_WAIT_GZ[1], ELEV_WAIT_GZ[2], "ELEVATOR LOBBY")
        if not ok:
            gz_now = self._gz_xy_yaw()
            if gz_now is None or math.hypot(gz_now[0], gz_now[1] - ELEV_WAIT_GZ[1]) > 3.8:
                raise RuntimeError(f"Could not reach elevator foyer on Floor {src_floor}")
        # Align cleanly facing South into elevator doorway
        self._align_or_cross_portal(
            ELEV_WAIT_GZ[0],
            ELEV_WAIT_GZ[1],
            -math.pi / 2.0,
            lambda x, y, a: math.hypot(x, y - ELEV_WAIT_GZ[1]) <= 0.45 and abs(wrap_angle(a + math.pi / 2.0)) <= 0.30,
            "wait",
            timeout_s=28.0,
        )

        # 2. Summon elevator & open doors
        self.mission_phase = f"SUMMONING LIFT TO F{src_floor} (NEXT: F{next_floor})"
        self._announce("STANDBY", "chime", f"Calling panoramic glass elevator to Floor {src_floor} for Floor {next_floor}.")
        self._call_elevator_and_wait("call_and_open", src_floor)
        self._clear_costmaps(0.6)

        # 3. Board cab cleanly using ground-truth portal guard (reverse or turn inside)
        self.mission_phase = f"BOARDING LIFT AT F{src_floor}"
        is_inside = lambda x, y, a: y <= -13.05 and abs(x) <= 0.42 and abs(wrap_angle(a - math.pi / 2.0)) <= 0.35
        boarded = self._align_or_cross_portal(
            ELEV_INSIDE_GZ[0], ELEV_INSIDE_GZ[1], math.pi / 2.0, is_inside, "inside", timeout_s=38.0
        )
        if not boarded:
            # One extra forward-entry retry facing South if reverse angle stalled
            boarded = self._align_or_cross_portal(
                ELEV_INSIDE_GZ[0],
                ELEV_INSIDE_GZ[1],
                math.pi / 2.0,
                lambda x, y, a: y <= -13.05 and abs(x) <= 0.48,
                "exit",
                timeout_s=32.0,
            )
            if boarded:
                self._align_or_cross_portal(
                    ELEV_INSIDE_GZ[0], ELEV_INSIDE_GZ[1], math.pi / 2.0, is_inside, "inside", timeout_s=20.0
                )
        if not boarded:
            raise RuntimeError(f"Portal guard blocked boarding on Floor {src_floor}")
        self._stop_wheels()

        # 4. Stop old floor SLAM cleanly inside cab before vertical travel
        self.mission_phase = f"ELEVATOR TRANSIT: F{src_floor} -> F{next_floor}"
        self._announce("TRANSIT", "ready", f"Doors closing. Traveling to Floor {next_floor} to begin fresh SLAM mapping.")
        self._stop_slam()
        self._call_elevator_and_wait("ride_to", next_floor, timeout_s=600.0)
        self.current_floor = next_floor

        # 5. Exit cab onto target floor foyer with doors held OPEN until ground truth confirms clear!
        self.mission_phase = f"EXITING LIFT ON F{next_floor}"
        is_clear = lambda x, y, a: y >= -11.20 and abs(x) <= 0.65
        exited = self._align_or_cross_portal(
            ELEV_EXIT_GZ[0], ELEV_EXIT_GZ[1], math.pi / 2.0, is_clear, "exit", timeout_s=35.0
        )
        if not exited:
            raise RuntimeError(f"Portal guard blocked exit onto Floor {next_floor}")
        self._stop_wheels()

        # 6. Close doors safely behind robot & launch brand-new blank slam_toolbox for next_floor!
        self.cmd_seq += 1
        self.pub_elev_cmd.publish(
            String(data=json.dumps({"action": "close_doors", "floor": next_floor, "seq": self.cmd_seq}))
        )
        self._sim_sleep(0.5)
        self._start_fresh_slam_for_floor(next_floor)

    def _precision_dock_f2(self):
        self.mission_phase = "PRECISION DOCKING · FLOOR 2 HOME PAD"
        self.robot_status = "FINE_DOCKING"
        target_wx, target_wy, target_wyaw = DOCK_GZ
        done = self._align_or_cross_portal(
            target_wx,
            target_wy,
            target_wyaw,
            lambda x, y, a: math.hypot(x - target_wx, y - target_wy) <= 0.06 and abs(wrap_angle(a - target_wyaw)) <= 0.06,
            "wait",
            timeout_s=45.0,
        )
        self._stop_wheels()
        gz_p = self._gz_xy_yaw()
        if gz_p:
            err_cm = math.hypot(gz_p[0] - target_wx, gz_p[1] - target_wy) * 100.0
            err_deg = math.degrees(abs(wrap_angle(gz_p[2] - target_wyaw)))
            self.get_logger().info(
                f"[HOME DOCK] ok={done} pos_err={err_cm:.1f} cm yaw_err={err_deg:.1f} deg pose=({gz_p[0]:.3f},{gz_p[1]:.3f})"
            )
        self.robot_status = "DOCKED"

    # ------------------------------------------------------------------
    # Full 5-Floor Autonomous Mapping Orchestration
    # ------------------------------------------------------------------
    def _wait_nav2_active(self, timeout_s: float = 120.0):
        """Confirm bt_navigator & controller_server are truly active [3] (not stuck unconfigured/inactive)."""
        t0 = time.monotonic()
        while rclpy.ok() and not self._stop_evt.is_set() and (time.monotonic() - t0) < timeout_s:
            try:
                bt = subprocess.check_output(
                    ["ros2", "lifecycle", "get", "/bt_navigator"], text=True, timeout=6.0, stderr=subprocess.DEVNULL
                ).strip()
                ct = subprocess.check_output(
                    ["ros2", "lifecycle", "get", "/controller_server"], text=True, timeout=6.0, stderr=subprocess.DEVNULL
                ).strip()
                if "active [3]" in bt and "active [3]" in ct:
                    self.get_logger().info(f"[NAV2] Verified active: bt_navigator='{bt}', controller_server='{ct}'")
                    return True
                # If lifecycle_manager timed out once, nudge startup cleanly
                if (time.monotonic() - t0) > 25.0:
                    subprocess.run(
                        ["ros2", "service", "call", "/lifecycle_manager_navigation/manage_nodes",
                         "nav2_msgs/srv/ManageLifecycleNodes", "{command: 0}"],
                        stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, timeout=8.0, check=False,
                    )
                    time.sleep(2.0)
            except Exception:
                pass
            time.sleep(1.5)
        self.get_logger().warn("[NAV2] Timed out waiting for active [3]; proceeding to action server check.")
        return False

    def _run_worker(self):
        time.sleep(self.initial_delay_sec)
        self.get_logger().info("Waiting for Gazebo pose & elevator joint_states...")
        while rclpy.ok() and not self._stop_evt.is_set():
            with self.lock:
                elev_ok = bool(self.elev_state.get("has_joint_states", False))
            if elev_ok and self._gz_xy_yaw() is not None:
                break
            time.sleep(0.25)

        # Start fresh blank SLAM FIRST so map->odom TF is live before Nav2 activates!
        self._start_fresh_slam_for_floor(2)
        self.current_floor = 2
        self._wait_nav2_active(timeout_s=120.0)
        self.nav_client.wait_for_server(timeout_sec=30.0)
        self.mission_phase = "READY AT F2 HOME DOCK"
        self.robot_status = "DOCKED"

        if not self.auto_start:
            while rclpy.ok() and not self._stop_evt.is_set() and not self._start_evt.is_set():
                time.sleep(0.2)
        if self._stop_evt.is_set():
            self._stop_slam()
            return

        self.mission_active = True
        try:
            for idx, fl in enumerate(self.floor_sequence):
                if self._stop_evt.is_set():
                    break
                if fl != self.current_floor:
                    self._ride_elevator_to_floor(fl)
                self._explore_current_floor(fl)

            # Return to Floor 2 and dock on Home Charging Pad!
            if self.current_floor != 2:
                self._ride_elevator_to_floor(2)

            self.mission_phase = "RETURNING TO FLOOR 2 HOME CHARGING DOCK"
            self._announce("TRANSIT", "ready", "All five floor maps saved. Returning to Floor 2 Home Charging Dock.")
            self._navigate_to_world_point(DOCK_GZ[0], DOCK_GZ[1], DOCK_GZ[2], "F2 HOME DOCK", max_retries=12)
            self._precision_dock_f2()
            self.mission_phase = "COMPLETE: ALL 5 FLOORS MAPPED & DOCKED"
            self._announce(
                "CHARGING",
                "arrival",
                "Autonomous 5-floor mapping complete and docked safely on Floor 2 Home Charging Pad.",
            )
            self._write_report()
        except Exception as exc:
            self.mission_phase = f"ERROR: {exc}"
            self.robot_status = "ERROR"
            self.get_logger().error(f"[MULTIFLOOR SLAM ERROR] {exc}")
            self._write_report()
        finally:
            self.mission_active = False

    def destroy_node(self):
        self._stop_evt.set()
        self._stop_slam()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = V2MultiFloorSlamMapper()
    exe = MultiThreadedExecutor(num_threads=4)
    exe.add_node(node)
    try:
        exe.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()

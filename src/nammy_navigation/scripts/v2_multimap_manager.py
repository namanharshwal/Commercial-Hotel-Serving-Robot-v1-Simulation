#!/usr/bin/env python3
# Commercial Hotel Serving Robot v2 — Autonomous 5-Floor Gazebo & ROS 2 Simulation
# Copyright (c) 2026 Naman Harshwal. All Rights Reserved.
# Lead Robotics, Software & Simulation Developer : Naman Harshwal <namanharshwal@gmail.com>
# Hardware, Mechanical Design & Roboroid Owner   : Rajkumar Rao
# License: Proprietary — All Rights Reserved (see LICENSE)
"""
Multi-Floor Occupancy Map Manager for Grand Celeste Hotel v2.

Handles atomic runtime floor switching on Nav2:
  1. Calls /map_server/load_map (nav2_msgs/srv/LoadMap) with the target floor map
  2. Clears both global and local costmaps
  3. Publishes /initialpose (with tight covariance around elevator cab portal)
  4. Confirms TF map -> base_footprint alignment + final costmap clear
  5. Reports status JSON on /v2/multimap/status (and handles /v2/multimap/switch)
"""

import json
import math
import os
import threading
import time

from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav2_msgs.srv import ClearEntireCostmap, LoadMap
import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from std_msgs.msg import String
import tf2_ros


FLOOR_MAP_FILENAMES = {
    1: "floor_1_lobby.yaml",
    2: "floor_2_dining.yaml",
    3: "floor_3_conference.yaml",
    4: "floor_4_suites.yaml",
    5: "floor_5_skylounge.yaml",
}


def resolve_v2_maps_dir() -> str:
    # Check env override, user runtime maps, installed nammy_gazebo & nammy_navigation shares
    candidates = []
    env_dir = os.environ.get("NAMMY_SIM_MAPS_DIR", "")
    if env_dir:
        candidates.append(os.path.join(env_dir, "v2"))
        candidates.append(env_dir)
    candidates.append(os.path.join(os.path.expanduser("~"), "nammy_sim_maps", "v2"))
    for pkg in ("nammy_gazebo", "nammy_navigation"):
        try:
            share = get_package_share_directory(pkg)
            candidates.append(os.path.join(share, "maps", "v2"))
        except Exception:
            pass
    for c in candidates:
        if os.path.isfile(os.path.join(c, "floor_2_dining.yaml")):
            return c
    return candidates[0] if candidates else ""


def quat_from_yaw(yaw: float):
    h = 0.5 * yaw
    return math.cos(h), 0.0, 0.0, math.sin(h)


class V2MultiMapManager(Node):
    def __init__(self):
        super().__init__("v2_multimap_manager")
        if not self.has_parameter("use_sim_time"):
            self.declare_parameter("use_sim_time", True)
        self.set_parameters([Parameter("use_sim_time", Parameter.Type.BOOL, True)])

        self.declare_parameter("maps_dir", resolve_v2_maps_dir())
        self.maps_dir = str(self.get_parameter("maps_dir").value)

        self.cb_group = ReentrantCallbackGroup()
        self.lock = threading.Lock()
        self.active_floor = 2
        self.busy = False
        self.last_seq = 0
        self.last_ok = True
        self.last_error = ""
        self.last_amcl_stamp_ns = 0
        self.last_amcl_pose = (0.0, 0.0, 0.0)
        self.last_cov_xy = 0.0

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        self.cli_load_map = self.create_client(
            LoadMap, "/map_server/load_map", callback_group=self.cb_group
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

        self.pub_init_pose = self.create_publisher(
            PoseWithCovarianceStamped, "/initialpose", 10
        )
        self.pub_status = self.create_publisher(String, "/v2/multimap/status", 10)

        self.sub_amcl = self.create_subscription(
            PoseWithCovarianceStamped,
            "/amcl_pose",
            self._on_amcl_pose,
            10,
            callback_group=self.cb_group,
        )
        self.sub_switch = self.create_subscription(
            String,
            "/v2/multimap/switch",
            self._on_switch_cmd,
            10,
            callback_group=self.cb_group,
        )

        self.create_timer(0.5, self._publish_status, callback_group=self.cb_group)
        self.get_logger().info(f"v2_multimap_manager ready (maps_dir={self.maps_dir})")

    def _on_amcl_pose(self, msg: PoseWithCovarianceStamped):
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        cov_xy = float(msg.pose.covariance[0] + msg.pose.covariance[7])
        now_ns = time.monotonic_ns()
        with self.lock:
            self.last_amcl_pose = (float(p.x), float(p.y), yaw)
            self.last_cov_xy = cov_xy
            self.last_amcl_stamp_ns = now_ns

    def _publish_status(self):
        with self.lock:
            payload = {
                "active_floor": self.active_floor,
                "busy": self.busy,
                "seq": self.last_seq,
                "ok": self.last_ok,
                "cov_xy": round(self.last_cov_xy, 5),
                "amcl_xy": [round(self.last_amcl_pose[0], 3), round(self.last_amcl_pose[1], 3)],
                "error": self.last_error,
            }
        self.pub_status.publish(String(data=json.dumps(payload)))

    def _on_switch_cmd(self, msg: String):
        raw = msg.data.strip()
        try:
            cmd = json.loads(raw)
        except Exception as exc:
            self.get_logger().error(f"Invalid multimap switch JSON '{raw}': {exc}")
            return

        floor = int(cmd.get("floor", 2))
        x = float(cmd.get("x", 21.50))
        y = float(cmd.get("y", 0.00))
        yaw = float(cmd.get("yaw", math.pi))
        seq = int(cmd.get("seq", self.last_seq + 1))

        if floor not in FLOOR_MAP_FILENAMES:
            self.get_logger().error(f"Unsupported floor {floor}")
            return

        with self.lock:
            if self.busy:
                self.get_logger().warn(f"Ignoring switch_floor={floor} while busy")
                return
            self.busy = True
            self.last_seq = seq
            self.last_error = ""

        t = threading.Thread(
            target=self._execute_switch, args=(floor, x, y, yaw, seq), daemon=True
        )
        t.start()

    def _call_sync(self, client, req, label: str, timeout_s: float = 12.0):
        if not client.wait_for_service(timeout_sec=timeout_s):
            raise RuntimeError(f"Service {label} unavailable after {timeout_s:.1f}s")
        fut = client.call_async(req)
        deadline = time.monotonic() + timeout_s
        while rclpy.ok() and not fut.done() and time.monotonic() < deadline:
            time.sleep(0.03)
        if not fut.done():
            raise RuntimeError(f"Service {label} call timed out")
        return fut.result()

    def _publish_initial_pose(self, x: float, y: float, yaw: float):
        msg = PoseWithCovarianceStamped()
        now_ns = self.get_clock().now().nanoseconds
        if now_ns > 0:
            msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "map"
        msg.pose.pose.position.x = float(x)
        msg.pose.pose.position.y = float(y)
        msg.pose.pose.position.z = 0.0
        qw, qx, qy, qz = quat_from_yaw(yaw)
        msg.pose.pose.orientation.w = qw
        msg.pose.pose.orientation.x = qx
        msg.pose.pose.orientation.y = qy
        msg.pose.pose.orientation.z = qz
        cov = [0.0] * 36
        cov[0] = 0.008
        cov[7] = 0.008
        cov[35] = 0.005
        msg.pose.covariance = cov
        self.pub_init_pose.publish(msg)

    def _sim_now(self) -> float:
        ns = self.get_clock().now().nanoseconds
        return ns * 1e-9 if ns > 0 else time.monotonic()

    def _sim_sleep(self, seconds: float):
        t0 = self._sim_now()
        while rclpy.ok() and (self._sim_now() - t0) < seconds:
            time.sleep(0.05)

    def _execute_switch(self, floor: int, x: float, y: float, yaw: float, seq: int):
        try:
            yaml_path = os.path.join(self.maps_dir, FLOOR_MAP_FILENAMES[floor])
            if not os.path.isfile(yaml_path):
                raise FileNotFoundError(f"Floor map YAML not found: {yaml_path}")

            self.get_logger().info(
                f"[MULTIMAP seq={seq}] Switching to Floor {floor}: {yaml_path} @ ({x:.2f}, {y:.2f}, yaw={yaw:.2f})"
            )

            # 1. Load new map into map_server
            req_map = LoadMap.Request()
            req_map.map_url = yaml_path
            res_map = self._call_sync(self.cli_load_map, req_map, "/map_server/load_map", timeout_s=15.0)
            if int(res_map.result) != 0:
                raise RuntimeError(f"LoadMap failed with result={res_map.result}")

            # 2. Initial costmap wipe before/after AMCL reset
            for cli, lbl in (
                (self.cli_clear_global, "/global_costmap/clear_entirely_global_costmap"),
                (self.cli_clear_local, "/local_costmap/clear_entirely_local_costmap"),
            ):
                try:
                    self._call_sync(cli, ClearEntireCostmap.Request(), lbl, timeout_s=4.0)
                except Exception as exc:
                    self.get_logger().warn(f"Pre-clear {lbl}: {exc}")

            # 3. Publish /initialpose robustly multiple times and verify TF convergence
            prev_stamp = self.last_amcl_stamp_ns
            for _ in range(3):
                self._publish_initial_pose(x, y, yaw)
                time.sleep(0.18)

            # Wait for fresh AMCL broadcast and map->base_footprint check
            t_wait = time.monotonic() + 3.5
            while rclpy.ok() and time.monotonic() < t_wait:
                with self.lock:
                    got_new = self.last_amcl_stamp_ns > prev_stamp
                    ax, ay, _ = self.last_amcl_pose
                if got_new and math.hypot(ax - x, ay - y) < 0.55:
                    break
                time.sleep(0.08)

            # Confirm TF map->base_footprint if available
            try:
                tf = self.tf_buffer.lookup_transform("map", "base_footprint", rclpy.time.Time())
                tx = tf.transform.translation.x
                ty = tf.transform.translation.y
                err = math.hypot(tx - x, ty - y)
                if err > 0.65:
                    self.get_logger().warn(f"TF map->base_footprint offset {err:.2f}m; re-seeding /initialpose")
                    self._publish_initial_pose(x, y, yaw)
                    time.sleep(0.45)
            except Exception:
                pass

            # 4. Wait for open-door /scan rays in sim-time, then perform final costmap clear
            self._sim_sleep(1.5)
            for cli, lbl in (
                (self.cli_clear_global, "/global_costmap/clear_entirely_global_costmap"),
                (self.cli_clear_local, "/local_costmap/clear_entirely_local_costmap"),
            ):
                try:
                    self._call_sync(cli, ClearEntireCostmap.Request(), lbl, timeout_s=4.0)
                except Exception as exc:
                    self.get_logger().warn(f"Post-clear {lbl}: {exc}")
            self._sim_sleep(0.6)

            with self.lock:
                self.active_floor = floor
                self.last_ok = True
                self.last_error = ""
            self.get_logger().info(f"[MULTIMAP seq={seq}] Switched cleanly to Floor {floor}")
        except Exception as exc:
            self.get_logger().error(f"[MULTIMAP seq={seq}] Switch error: {exc}")
            with self.lock:
                self.last_ok = False
                self.last_error = str(exc)
        finally:
            with self.lock:
                self.busy = False


def main(args=None):
    rclpy.init(args=args)
    node = V2MultiMapManager()
    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()

#!/usr/bin/env python3
# Commercial Hotel Serving Robot v2 — Autonomous 5-Floor Gazebo & ROS 2 Simulation
# Copyright (c) 2026 Naman Harshwal. All Rights Reserved.
# Lead Robotics, Software & Simulation Developer : Naman Harshwal <namanharshwal@gmail.com>
# Hardware, Mechanical Design & Roboroid Owner   : Rajkumar Rao
# License: Proprietary — All Rights Reserved (see LICENSE)
"""
ROS 2 Controller for the 5-Floor Panoramic Glass Elevator in Gazebo Harmonic.

Manages safety door interlocks (all landing + cab doors locked closed prior to
cabin elevation), smooth trapezoidal cabin motion, synchronized cab + floor
landing door actuation, and /v2/elevator/state JSON status telemetry.
"""

import json
import math
import threading
import time

import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64, String


FLOOR_JOINT_POS = {
    1: -3.525,
    2: 0.000,
    3: 3.480,
    4: 6.980,
    5: 10.480,
}

FLOOR_Z = {
    1: 0.120,
    2: 3.645,
    3: 7.125,
    4: 10.625,
    5: 14.125,
}

DOOR_CLOSED_POS = 0.0
DOOR_OPEN_POS = 0.82
CABIN_SPEED_MPS = 1.35  # High-speed commercial panoramic elevator (~2.6s per floor)
DOOR_SPEED_MPS = 0.90


class V2ElevatorController(Node):
    def __init__(self):
        super().__init__("v2_elevator_controller")
        if not self.has_parameter("use_sim_time"):
            self.declare_parameter("use_sim_time", True)
        self.set_parameters([Parameter("use_sim_time", Parameter.Type.BOOL, True)])

        self.lock = threading.Lock()
        self.joint_pos = {}
        self.has_joint_states = False

        # Tracked targets held at 20 Hz on Gazebo PID joint position controllers
        self.target_cabin = FLOOR_JOINT_POS[2]
        self.target_cab_door = DOOR_CLOSED_POS
        self.target_floor_doors = {fk: DOOR_CLOSED_POS for fk in FLOOR_JOINT_POS}

        # Public telemetry state
        self.current_floor = 2
        self.doors_open_floor = None
        self.phase = "idle"
        self.moving = False
        self.busy = False
        self.last_seq = 0
        self.last_error = ""

        # Publishers to bridged Gazebo JointPositionController topics
        self.pub_cabin = self.create_publisher(Float64, "/elevator/cabin/cmd_pos", 10)
        self.pub_cab_l = self.create_publisher(Float64, "/elevator/cab_door_l/cmd_pos", 10)
        self.pub_cab_r = self.create_publisher(Float64, "/elevator/cab_door_r/cmd_pos", 10)
        self.pub_floor_doors = {}
        for fk in FLOOR_JOINT_POS:
            self.pub_floor_doors[fk] = (
                self.create_publisher(Float64, f"/elevator/f{fk}_door_l/cmd_pos", 10),
                self.create_publisher(Float64, f"/elevator/f{fk}_door_r/cmd_pos", 10),
            )

        self.pub_state = self.create_publisher(String, "/v2/elevator/state", 10)
        self.sub_js = self.create_subscription(
            JointState, "/elevator/joint_states", self._on_joint_states, 20
        )
        self.sub_cmd = self.create_subscription(
            String, "/v2/elevator/command", self._on_command, 10
        )

        # 20 Hz continuous setpoint + telemetry timer
        self.create_timer(0.05, self._publish_loop)
        self._worker = None
        self.get_logger().info("v2_elevator_controller initialized (resting at Floor 2, doors locked closed)")

    def _on_joint_states(self, msg: JointState):
        with self.lock:
            for name, pos in zip(msg.name, msg.position):
                self.joint_pos[name] = float(pos)
            self.has_joint_states = True

    def _publish_loop(self):
        with self.lock:
            cab = self.target_cabin
            cd = self.target_cab_door
            fdoors = dict(self.target_floor_doors)
            real_cab = self.joint_pos.get("cabin_lift_joint", cab)

        self.pub_cabin.publish(Float64(data=cab))
        self.pub_cab_l.publish(Float64(data=cd))
        self.pub_cab_r.publish(Float64(data=cd))
        for fk, (pl, pr) in self.pub_floor_doors.items():
            d = fdoors[fk]
            pl.publish(Float64(data=d))
            pr.publish(Float64(data=d))

        # Estimate closest floor from real cabin height
        closest_fl = min(FLOOR_JOINT_POS, key=lambda k: abs(FLOOR_JOINT_POS[k] - real_cab))
        with self.lock:
            if not self.moving:
                self.current_floor = closest_fl
            state = {
                "current_floor": self.current_floor,
                "closest_floor": closest_fl,
                "cabin_joint_pos": round(real_cab, 4),
                "cabin_z": round(FLOOR_Z[2] + real_cab, 4),
                "target_cabin": round(cab, 4),
                "doors_open_floor": self.doors_open_floor,
                "phase": self.phase,
                "moving": self.moving,
                "busy": self.busy,
                "seq": self.last_seq,
                "has_joint_states": self.has_joint_states,
                "error": self.last_error,
            }
        self.pub_state.publish(String(data=json.dumps(state)))

    def _on_command(self, msg: String):
        raw = msg.data.strip()
        try:
            cmd = json.loads(raw)
        except Exception:
            # Support concise text syntax like "call_3" or "close"
            parts = raw.lower().split("_")
            if parts[0] == "close":
                cmd = {"action": "close_doors", "seq": self.last_seq + 1}
            elif parts[0] in ("call", "ride") and len(parts) == 2 and parts[1].isdigit():
                cmd = {
                    "action": "call_and_open" if parts[0] == "call" else "ride_to",
                    "floor": int(parts[1]),
                    "seq": self.last_seq + 1,
                }
            else:
                self.get_logger().warn(f"Invalid elevator command: {raw}")
                return

        action = str(cmd.get("action", "")).strip().lower()
        target_floor = int(cmd.get("floor", self.current_floor))
        seq = int(cmd.get("seq", self.last_seq + 1))

        if target_floor not in FLOOR_JOINT_POS:
            self.get_logger().error(f"Unsupported elevator floor: {target_floor}")
            return

        with self.lock:
            if self.busy:
                self.get_logger().warn(f"Ignoring elevator cmd '{action}' while busy in '{self.phase}'")
                return
            self.busy = True
            self.last_seq = seq
            self.last_error = ""

        t = threading.Thread(
            target=self._execute_sequence, args=(action, target_floor, seq), daemon=True
        )
        t.start()

    def _sim_now(self) -> float:
        ns = self.get_clock().now().nanoseconds
        if ns > 0:
            return ns * 1e-9
        return time.monotonic()

    def _sim_sleep(self, seconds: float):
        start = self._sim_now()
        while rclpy.ok() and (self._sim_now() - start) < seconds:
            time.sleep(0.02)

    def _get_joint(self, name: str, fallback: float) -> float:
        with self.lock:
            return self.joint_pos.get(name, fallback)

    def _close_all_doors_blocking(self, timeout_s: float = 8.0):
        with self.lock:
            self.phase = "closing_doors"
            self.doors_open_floor = None
            start_cab = self.target_cab_door
            start_fl = dict(self.target_floor_doors)

        # Ramp doors closed smoothly over ~0.65s true elapsed sim time
        dur = 0.65
        t_start = self._sim_now()
        while rclpy.ok():
            u = min(1.0, max(0.0, (self._sim_now() - t_start) / dur))
            with self.lock:
                self.target_cab_door = start_cab * (1.0 - u)
                for fk in self.target_floor_doors:
                    self.target_floor_doors[fk] = start_fl[fk] * (1.0 - u)
            if u >= 1.0:
                break
            time.sleep(0.03)

        # Confirm physical interlock closed via Gazebo JointStates
        t0 = self._sim_now()
        while rclpy.ok() and (self._sim_now() - t0) < timeout_s:
            max_open = max(
                abs(self._get_joint("cab_door_l_joint", 0.0)),
                abs(self._get_joint("cab_door_r_joint", 0.0)),
                *[
                    max(
                        abs(self._get_joint(f"f{fk}_door_l_joint", 0.0)),
                        abs(self._get_joint(f"f{fk}_door_r_joint", 0.0)),
                    )
                    for fk in FLOOR_JOINT_POS
                ],
            )
            if max_open <= 0.045:
                return
            self._sim_sleep(0.05)

    def _move_cabin_blocking(self, target_floor: int, timeout_s: float = 60.0):
        target_pos = FLOOR_JOINT_POS[target_floor]
        cur_pos = self._get_joint("cabin_lift_joint", self.target_cabin)
        dist = target_pos - cur_pos

        if abs(dist) <= 0.025:
            with self.lock:
                self.target_cabin = target_pos
                self.moving = False
        else:
            with self.lock:
                self.phase = f"moving_to_f{target_floor}"
                self.moving = True

            duration = max(0.8, abs(dist) / CABIN_SPEED_MPS)
            t_start = self._sim_now()
            while rclpy.ok():
                u = min(1.0, max(0.0, (self._sim_now() - t_start) / duration))
                # Smoothstep cosine velocity easing (zero jerk start & arrival!)
                ease = 0.5 - 0.5 * math.cos(math.pi * u)
                with self.lock:
                    self.target_cabin = cur_pos + dist * ease
                if u >= 1.0:
                    break
                time.sleep(0.03)

            with self.lock:
                self.target_cabin = target_pos

        # Wait for flush leveling (+/- 2.5 mm, bounded sim wait) so casters cross cleanly
        t0 = self._sim_now()
        settled_ticks = 0
        while rclpy.ok() and (self._sim_now() - t0) < timeout_s:
            real = self._get_joint("cabin_lift_joint", target_pos)
            elapsed = self._sim_now() - t0
            ok_band = (
                abs(real - target_pos) <= 0.0025
                if elapsed < 10.0
                else (abs(real - target_pos) <= 0.005 and real >= (target_pos - 0.002))
            )
            if ok_band:
                settled_ticks += 1
                if settled_ticks >= 3:
                    break
            else:
                settled_ticks = 0
            time.sleep(0.05)

        self._sim_sleep(0.25)  # Allow integral PID to settle residual sag before opening doors
        with self.lock:
            self.moving = False
            self.current_floor = target_floor

    def _open_floor_doors_blocking(self, floor: int, timeout_s: float = 8.0):
        with self.lock:
            self.phase = f"opening_f{floor}_doors"
            for fk in self.target_floor_doors:
                self.target_floor_doors[fk] = DOOR_CLOSED_POS

        dur = 0.65
        t_start = self._sim_now()
        while rclpy.ok():
            u = min(1.0, max(0.0, (self._sim_now() - t_start) / dur))
            a = 0.5 - 0.5 * math.cos(math.pi * u)
            pos = DOOR_OPEN_POS * a
            with self.lock:
                self.target_cab_door = pos
                self.target_floor_doors[floor] = pos
            if u >= 1.0:
                break
            time.sleep(0.03)

        t0 = self._sim_now()
        while rclpy.ok() and (self._sim_now() - t0) < timeout_s:
            c_l = self._get_joint("cab_door_l_joint", DOOR_OPEN_POS)
            c_r = self._get_joint("cab_door_r_joint", DOOR_OPEN_POS)
            f_l = self._get_joint(f"f{floor}_door_l_joint", DOOR_OPEN_POS)
            f_r = self._get_joint(f"f{floor}_door_r_joint", DOOR_OPEN_POS)
            if min(c_l, c_r, f_l, f_r) >= (DOOR_OPEN_POS - 0.06):
                break
            self._sim_sleep(0.05)

        with self.lock:
            self.doors_open_floor = floor
            self.phase = "doors_open"

    def _execute_sequence(self, action: str, target_floor: int, seq: int):
        try:
            self.get_logger().info(f"[ELEVATOR seq={seq}] Executing '{action}' -> Floor {target_floor} (sim_t={self._sim_now():.2f})")
            if action == "close_doors":
                self._close_all_doors_blocking()
                with self.lock:
                    self.phase = "idle"
            elif action in ("call_and_open", "ride_to"):
                real_cab = self._get_joint("cabin_lift_joint", self.target_cabin)
                already_there = (
                    abs(real_cab - FLOOR_JOINT_POS[target_floor]) <= 0.0025
                    and self.doors_open_floor == target_floor
                )
                if not already_there:
                    t_s0 = self._sim_now()
                    max_open = max(
                        abs(self._get_joint("cab_door_l_joint", 0.0)),
                        abs(self._get_joint("cab_door_r_joint", 0.0)),
                        *[
                            max(
                                abs(self._get_joint(f"f{fk}_door_l_joint", 0.0)),
                                abs(self._get_joint(f"f{fk}_door_r_joint", 0.0)),
                            )
                            for fk in FLOOR_JOINT_POS
                        ],
                    )
                    if max_open > 0.045:
                        self._close_all_doors_blocking()
                    t_s1 = self._sim_now()
                    self._move_cabin_blocking(target_floor)
                    t_s2 = self._sim_now()
                    self._open_floor_doors_blocking(target_floor)
                    t_s3 = self._sim_now()
                    self.get_logger().info(
                        f"[ELEVATOR seq={seq}] Phase sim_dt: close={t_s1-t_s0:.2f}s move={t_s2-t_s1:.2f}s open={t_s3-t_s2:.2f}s"
                    )
                else:
                    with self.lock:
                        self.doors_open_floor = target_floor
                        self.phase = "doors_open"
            else:
                raise ValueError(f"Unknown action '{action}'")
            self.get_logger().info(
                f"[ELEVATOR seq={seq}] Complete: floor={self.current_floor}, phase={self.phase}"
            )
        except Exception as exc:
            self.get_logger().error(f"Elevator sequence failed: {exc}")
            with self.lock:
                self.moving = False
                self.phase = "error"
                self.last_error = str(exc)
        finally:
            with self.lock:
                self.busy = False


def main(args=None):
    rclpy.init(args=args)
    node = V2ElevatorController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()

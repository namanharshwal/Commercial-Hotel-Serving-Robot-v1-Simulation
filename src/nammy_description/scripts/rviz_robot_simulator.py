#!/usr/bin/env python3
# Commercial Hotel Serving Robot v1 — Autonomous Gazebo & ROS 2 Simulation
# Copyright (c) 2026 Naman Harshwal. All Rights Reserved.
# Lead Robotics, Software & Simulation Developer : Naman Harshwal <namanharshwal@gmail.com>
# Hardware, Mechanical Design & Roboroid Owner   : Rajkumar Rao
# License: Proprietary — All Rights Reserved (see LICENSE)
"""
RViz2 Full-Scale Kinematic & Dimension Simulator for Nammy Serving Robot.

Modes:
  - Full RViz simulation (`markers_only=False`): integrates /cmd_vel using exact CAD
    wheel radius (0.050 m) and separation (0.380 m), broadcasts odom -> base_footprint
    TF, /odom, wheel /joint_states, optional simulated /scan room, and real-dimension
    bounding markers on /nammy/sim_dimensions.
  - Dimension overlay only (`markers_only=True`): publishes only the toggleable
    real-dimension wireframe & callout MarkerArray alongside live robot hardware.
"""

import math
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from geometry_msgs.msg import Twist, TransformStamped, Point
from nav_msgs.msg import Odometry
from sensor_msgs.msg import JointState, LaserScan
from visualization_msgs.msg import Marker, MarkerArray
from std_msgs.msg import ColorRGBA
from tf2_ros import TransformBroadcaster


def _box_wireframe_points(x0: float, x1: float, y0: float, y1: float, z0: float, z1: float):
    """Return 12 edge vertex pairs for a 3D axis-aligned wireframe box."""
    c = [
        (x0, y0, z0), (x1, y0, z0), (x1, y1, z0), (x0, y1, z0),
        (x0, y0, z1), (x1, y0, z1), (x1, y1, z1), (x0, y1, z1),
    ]
    edges = [
        (0, 1), (1, 2), (2, 3), (3, 0),
        (4, 5), (5, 6), (6, 7), (7, 4),
        (0, 4), (1, 5), (2, 6), (3, 7),
    ]
    pts = []
    for a, b in edges:
        pts.append(Point(x=c[a][0], y=c[a][1], z=c[a][2]))
        pts.append(Point(x=c[b][0], y=c[b][1], z=c[b][2]))
    return pts


class RvizRobotSimulator(Node):
    def __init__(self):
        super().__init__('rviz_robot_simulator')

        self.declare_parameter('markers_only', False)
        self.declare_parameter('publish_joint_states', True)
        self.declare_parameter('publish_sim_scan', True)
        self.declare_parameter('wheel_radius', 0.050)
        self.declare_parameter('wheel_separation', 0.380)

        self.markers_only = bool(self.get_parameter('markers_only').value)
        self.publish_joints = bool(self.get_parameter('publish_joint_states').value)
        self.publish_sim_scan = bool(self.get_parameter('publish_sim_scan').value)
        self.wheel_r = float(self.get_parameter('wheel_radius').value)
        self.wheel_b = float(self.get_parameter('wheel_separation').value)

        tl_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.marker_pub = self.create_publisher(MarkerArray, '/nammy/sim_dimensions', tl_qos)
        self.marker_timer = self.create_timer(1.0, self._publish_dimension_markers)
        self._publish_dimension_markers()

        if self.markers_only:
            self.get_logger().info('RViz Dimension Overlay active (live hardware drives TF/odom/joints).')
            return

        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0
        self.left_pos = 0.0
        self.right_pos = 0.0
        self.cmd_v = 0.0
        self.cmd_w = 0.0
        self.last_cmd_time = self.get_clock().now()
        self.last_step_time = self.get_clock().now()

        self.tf_broadcaster = TransformBroadcaster(self)
        self.odom_pub = self.create_publisher(Odometry, '/odom', 10)
        self.joint_pub = self.create_publisher(JointState, '/joint_states', 10) if self.publish_joints else None
        self.scan_pub = self.create_publisher(LaserScan, '/scan', 10) if self.publish_sim_scan else None
        self.cmd_sub = self.create_subscription(Twist, '/cmd_vel', self._cmd_cb, 10)

        self.sim_timer = self.create_timer(0.02, self._step_simulation)  # 50 Hz
        self.scan_counter = 0
        self.get_logger().info(
            f'RViz Full-Body Simulation ready (r={self.wheel_r:.3f}m, track={self.wheel_b:.3f}m, 0.806x0.581x1.626m).'
        )

    def _cmd_cb(self, msg: Twist):
        v = float(msg.linear.x)
        w = float(msg.angular.z)
        if not (math.isfinite(v) and math.isfinite(w)):
            return
        self.cmd_v = max(-1.2, min(1.2, v))
        self.cmd_w = max(-2.5, min(2.5, w))
        self.last_cmd_time = self.get_clock().now()

    def _step_simulation(self):
        now = self.get_clock().now()
        dt = (now - self.last_step_time).nanoseconds / 1e9
        self.last_step_time = now
        if dt <= 0.0 or dt > 0.5:
            dt = 0.02

        cmd_age = (now - self.last_cmd_time).nanoseconds / 1e9
        v = 0.0 if cmd_age > 0.6 else self.cmd_v
        w = 0.0 if cmd_age > 0.6 else self.cmd_w

        d_theta = w * dt
        mid_yaw = self.yaw + 0.5 * d_theta
        self.x += v * math.cos(mid_yaw) * dt
        self.y += v * math.sin(mid_yaw) * dt
        self.yaw = math.atan2(math.sin(self.yaw + d_theta), math.cos(self.yaw + d_theta))

        w_l = (v - w * self.wheel_b * 0.5) / self.wheel_r
        w_r = (v + w * self.wheel_b * 0.5) / self.wheel_r
        self.left_pos += w_l * dt
        self.right_pos += w_r * dt

        stamp = now.to_msg()
        qz = math.sin(self.yaw * 0.5)
        qw = math.cos(self.yaw * 0.5)

        t = TransformStamped()
        t.header.stamp = stamp
        t.header.frame_id = 'odom'
        t.child_frame_id = 'base_footprint'
        t.transform.translation.x = self.x
        t.transform.translation.y = self.y
        t.transform.rotation.z = qz
        t.transform.rotation.w = qw
        self.tf_broadcaster.sendTransform(t)

        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'base_footprint'
        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y
        odom.pose.pose.orientation.z = qz
        odom.pose.pose.orientation.w = qw
        odom.twist.twist.linear.x = v
        odom.twist.twist.angular.z = w
        self.odom_pub.publish(odom)

        if self.joint_pub is not None:
            js = JointState()
            js.header.stamp = stamp
            js.name = ['left_wheel_joint', 'right_wheel_joint', 'ltwheeljt', 'rtwheeljt']
            js.position = [self.left_pos, self.right_pos, self.left_pos, self.right_pos]
            js.velocity = [w_l, w_r, w_l, w_r]
            self.joint_pub.publish(js)

        self.scan_counter += 1
        if self.scan_pub is not None and (self.scan_counter % 5 == 0):
            self._publish_room_scan(stamp)

    def _publish_room_scan(self, stamp):
        """Synthesize a clean 360-deg room perimeter (5m x 5m) in laser_frame."""
        scan = LaserScan()
        scan.header.stamp = stamp
        scan.header.frame_id = 'laser_frame'
        num_beams = 360
        scan.angle_min = -math.pi
        scan.angle_max = math.pi - (2.0 * math.pi / num_beams)
        scan.angle_increment = 2.0 * math.pi / num_beams
        scan.time_increment = 0.0
        scan.scan_time = 0.1
        scan.range_min = 0.12
        scan.range_max = 12.0

        lx = self.x + 0.215 * math.cos(self.yaw)
        ly = self.y + 0.215 * math.sin(self.yaw)
        room_half = 3.0
        ranges = []
        for i in range(num_beams):
            ang = self.yaw + scan.angle_min + i * scan.angle_increment
            dx = math.cos(ang)
            dy = math.sin(ang)
            best_r = scan.range_max
            if abs(dx) > 1e-6:
                for wx in (-room_half, room_half):
                    t = (wx - lx) / dx
                    if t > scan.range_min:
                        y_hit = ly + t * dy
                        if abs(y_hit) <= room_half and t < best_r:
                            best_r = t
            if abs(dy) > 1e-6:
                for wy in (-room_half, room_half):
                    t = (wy - ly) / dy
                    if t > scan.range_min:
                        x_hit = lx + t * dx
                        if abs(x_hit) <= room_half and t < best_r:
                            best_r = t
            ranges.append(float(best_r))
        scan.ranges = ranges
        self.scan_pub.publish(scan)

    def _publish_dimension_markers(self):
        """Publish 1:1 CAD bounding envelope & physical dimension readout on base_footprint."""
        now = self.get_clock().now().to_msg()
        arr = MarkerArray()

        # 1. Outer body bounding box (chassis rear -0.2982 to tray front +0.5080, width +-0.2907, H=1.6256)
        bbox = Marker()
        bbox.header.frame_id = 'base_footprint'
        bbox.header.stamp = now
        bbox.ns = 'real_dimensions'
        bbox.id = 1
        bbox.type = Marker.LINE_LIST
        bbox.action = Marker.ADD
        bbox.scale.x = 0.008
        bbox.color = ColorRGBA(r=0.05, g=0.85, b=1.0, a=0.75)
        bbox.points = _box_wireframe_points(-0.2982, 0.5080, -0.2907, 0.2907, 0.0, 1.6256)
        arr.markers.append(bbox)

        # 2. Wheel track width bar (y = -0.190 to +0.190 at axle height z = 0.050 m)
        track = Marker()
        track.header.frame_id = 'base_footprint'
        track.header.stamp = now
        track.ns = 'real_dimensions'
        track.id = 2
        track.type = Marker.LINE_LIST
        track.action = Marker.ADD
        track.scale.x = 0.012
        track.color = ColorRGBA(r=1.0, g=0.65, b=0.0, a=0.9)
        track.points = [Point(x=0.0, y=-0.190, z=0.050), Point(x=0.0, y=0.190, z=0.050)]
        arr.markers.append(track)

        # 3-6. Space-free single-token labels around the CAD wireframe (avoids ARM64 OGRE MovableText space advance bug)
        for idx, (px, py, pz, scale_z, text_str, color) in enumerate([
            (0.10, 0.0, 1.73, 0.055, "NAMMY_1:1_CAD", ColorRGBA(r=0.25, g=0.95, b=1.0, a=0.95)),
            (-0.34, 0.34, 0.85, 0.052, "H=1.626m", ColorRGBA(r=1.0, g=1.0, b=1.0, a=0.95)),
            (0.56, 0.0, 0.07, 0.048, "L=0.806m", ColorRGBA(r=0.25, g=0.95, b=1.0, a=0.95)),
            (0.05, -0.36, 0.07, 0.048, "W=0.581m", ColorRGBA(r=1.0, g=0.72, b=0.20, a=0.95)),
        ], start=3):
            txt = Marker()
            txt.header.frame_id = 'base_footprint'
            txt.header.stamp = now
            txt.ns = 'real_dimensions'
            txt.id = idx
            txt.type = Marker.TEXT_VIEW_FACING
            txt.action = Marker.ADD
            txt.pose.position.x = px
            txt.pose.position.y = py
            txt.pose.position.z = pz
            txt.scale.z = scale_z
            txt.color = color
            txt.text = text_str
            arr.markers.append(txt)

        self.marker_pub.publish(arr)


def main(args=None):
    rclpy.init(args=args)
    node = RvizRobotSimulator()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()

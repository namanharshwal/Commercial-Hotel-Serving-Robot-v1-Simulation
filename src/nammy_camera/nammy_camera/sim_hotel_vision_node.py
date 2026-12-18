#!/usr/bin/env python3
# Commercial Hotel Serving Robot v2 — Autonomous 5-Floor Gazebo & ROS 2 Simulation
# Copyright (c) 2026 Naman Harshwal. All Rights Reserved.
# Lead Robotics, Software & Simulation Developer : Naman Harshwal <namanharshwal@gmail.com>
# Hardware, Mechanical Design & Roboroid Owner   : Rajkumar Rao
# License: Proprietary — All Rights Reserved (see LICENSE)
"""
Gazebo Simulation Hotel Vision Perception Node for Nammy v1.1.

Processes `/camera/image_raw` in real time using CPU-efficient OpenCV HOG
pedestrian/guest detection fused with calibrated indoor HSV + contour geometry
for seated guests, dining tables/dishes, chairs, and bellhop luggage carts.

Publishes:
  - /camera/image_segmented     (sensor_msgs/Image, bgr8 with segmentation HUD)
  - /vision/hotel_summary       (std_msgs/String JSON parsed by RViz2 CameraPanel)
  - /vision/projected_markers   (visualization_msgs/MarkerArray 3D frustum + dets)
  - /vision/projected_points    (sensor_msgs/PointCloud2 floor-projected camera feed)
  - /vision/projected_image_cloud (sensor_msgs/PointCloud2 3D frustum camera screen)
"""

import json
import math
import time
from typing import List, Tuple

from builtin_interfaces.msg import Duration
import cv2
from geometry_msgs.msg import Point
import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CameraInfo, Image, PointCloud2, PointField
from std_msgs.msg import ColorRGBA, Header, String
from visualization_msgs.msg import Marker, MarkerArray


class SimHotelVisionNode(Node):
    def __init__(self):
        super().__init__('sim_hotel_vision_node')
        self.bridge = CvBridge()
        self.hog = cv2.HOGDescriptor()
        self.hog.setSVMDetector(cv2.HOGDescriptor_getDefaultPeopleDetector())

        self.last_proc_t = 0.0
        self.min_interval = 0.075  # ~13 Hz CPU cap so Gazebo keeps full frame rate
        self.fps_ema = 12.0
        self.active_mode = "SERVICE"

        qos_img = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        qos_reliable = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=2,
        )
        self.raw_sub = self.create_subscription(Image, '/camera/image_raw', self.on_image, qos_img)
        self.info_sub = self.create_subscription(CameraInfo, '/camera/camera_info', self.on_camera_info, 10)
        self.status_sub = self.create_subscription(String, '/hotel_service/status', self.on_status, 10)
        self.seg_pub = self.create_publisher(Image, '/camera/image_segmented', qos_reliable)
        self.summary_pub = self.create_publisher(String, '/vision/hotel_summary', 10)
        self.proj_marker_pub = self.create_publisher(MarkerArray, '/vision/projected_markers', 10)
        self.proj_cloud_pub = self.create_publisher(PointCloud2, '/vision/projected_points', qos_reliable)
        self.proj_img_cloud_pub = self.create_publisher(PointCloud2, '/vision/projected_image_cloud', qos_reliable)

        # Chest camera mount & pinhole defaults (640x480, 60 deg HFOV from Gazebo SDF/URDF)
        self.cam_x = 0.087
        self.cam_y = 0.0
        self.cam_z = 1.312
        self.img_w = 640
        self.img_h = 480
        self.fx = 554.3827
        self.fy = 554.3827
        self.cx = 320.0
        self.cy = 240.0
        self.screen_d = 2.85
        self.screen_w = 112
        self.screen_h = 84
        self.ground_z = 0.03
        self.last_detections: List[Tuple[str, float, float, float, Tuple[float, float, float]]] = []
        self.last_image_t = 0.0
        self.last_raw_bgr = None
        self.last_seg_bgr = None
        self.last_stamp = None
        self._proj_cache_key = None
        self._rebuild_projection_cache()

        self.create_timer(0.5, self._timer_publish_projected)
        self.get_logger().info(
            "SimHotelVisionNode initialized -> /camera/image_segmented, /vision/hotel_summary, "
            "/vision/projected_markers, /vision/projected_points & /vision/projected_image_cloud"
        )

    def on_camera_info(self, msg: CameraInfo):
        if msg.width > 0 and msg.height > 0 and msg.k[0] > 1.0:
            self.img_w = int(msg.width)
            self.img_h = int(msg.height)
            self.fx = float(msg.k[0])
            self.fy = float(msg.k[4]) if msg.k[4] > 1.0 else float(msg.k[0])
            self.cx = float(msg.k[2])
            self.cy = float(msg.k[5])
            self._rebuild_projection_cache()

    def _rebuild_projection_cache(self):
        """Precompute vectorized 3D frustum-screen and ground-plane inverse pinhole lookup tables."""
        key = (self.img_w, self.img_h, round(self.fx, 2), round(self.fy, 2), round(self.cx, 2), round(self.cy, 2))
        if self._proj_cache_key == key:
            return
        self._proj_cache_key = key

        # 1. Upright 3D projection screen inside camera FOV at d = self.screen_d
        us = np.linspace(0.0, float(self.img_w - 1), self.screen_w, dtype=np.float32)
        vs = np.linspace(0.0, float(self.img_h - 1), self.screen_h, dtype=np.float32)
        uu, vv = np.meshgrid(us, vs)
        self._scr_x = np.full(uu.size, self.cam_x + self.screen_d, dtype=np.float32)
        self._scr_y = (((self.cx - uu) / max(1.0, self.fx)) * self.screen_d).ravel().astype(np.float32)
        self._scr_z = np.maximum(
            0.03,
            self.cam_z + ((self.cy - vv) / max(1.0, self.fy)) * self.screen_d,
        ).ravel().astype(np.float32)

        # 2. Ground-plane (z = self.ground_z) inverse homography lookup indices into (img_h, img_w)
        half_hfov = math.atan2(0.5 * self.img_w, self.fx)
        tan_h = math.tan(half_hfov)
        d_min = max(1.2, (self.cam_z - self.ground_z) * self.fy / max(10.0, (self.img_h - 1 - self.cy)) + 0.02)
        d_max = 7.20
        xg_vals = np.arange(self.cam_x + d_min, self.cam_x + d_max, 0.050, dtype=np.float32)
        max_lat = d_max * tan_h + 0.1
        yg_vals = np.arange(-max_lat, max_lat, 0.050, dtype=np.float32)
        xg_grid, yg_grid = np.meshgrid(xg_vals, yg_vals)
        dx = xg_grid - self.cam_x
        dy = yg_grid - self.cam_y
        dz = self.ground_z - self.cam_z
        u_proj = np.round(self.cx - self.fx * (dy / dx)).astype(np.int32)
        v_proj = np.round(self.cy - self.fy * (dz / dx)).astype(np.int32)
        valid = (u_proj >= 0) & (u_proj < self.img_w) & (v_proj >= int(self.cy + 4)) & (v_proj < self.img_h)
        self._gnd_x = xg_grid[valid].astype(np.float32)
        self._gnd_y = yg_grid[valid].astype(np.float32)
        self._gnd_z = np.full(self._gnd_x.size, self.ground_z, dtype=np.float32)
        self._gnd_u = u_proj[valid]
        self._gnd_v = v_proj[valid]

    def on_status(self, msg: String):
        self.active_mode = msg.data.split('|')[0].replace("Status:", "").strip()

    @staticmethod
    def _merge_boxes(boxes: List[Tuple[int, int, int, int]], iou_thresh: float = 0.35) -> List[Tuple[int, int, int, int]]:
        if not boxes:
            return []
        arr = np.array(boxes, dtype=np.float32)
        x1, y1 = arr[:, 0], arr[:, 1]
        x2, y2 = arr[:, 0] + arr[:, 2], arr[:, 1] + arr[:, 3]
        areas = (x2 - x1) * (y2 - y1)
        order = np.argsort(-areas)
        keep = []
        while order.size > 0:
            i = int(order[0])
            keep.append((int(x1[i]), int(y1[i]), int(arr[i, 2]), int(arr[i, 3])))
            xx1 = np.maximum(x1[i], x1[order[1:]])
            yy1 = np.maximum(y1[i], y1[order[1:]])
            xx2 = np.minimum(x2[i], x2[order[1:]])
            yy2 = np.minimum(y2[i], y2[order[1:]])
            inter = np.maximum(0.0, xx2 - xx1) * np.maximum(0.0, yy2 - yy1)
            union = areas[i] + areas[order[1:]] - inter + 1e-6
            inds = np.where((inter / union) <= iou_thresh)[0]
            order = order[inds + 1]
        return keep

    @staticmethod
    def _draw_bracket_box(img, x, y, w, h, color, label, alpha=0.16):
        overlay = img.copy()
        cv2.rectangle(overlay, (x, y), (x + w, y + h), color, -1)
        cv2.addWeighted(overlay, alpha, img, 1.0 - alpha, 0, img)
        cv2.rectangle(img, (x, y), (x + w, y + h), color, 1)
        cl = max(8, min(18, min(w, h) // 3))
        for cx, cy, sx, sy in [
            (x, y, 1, 1),
            (x + w, y, -1, 1),
            (x, y + h, 1, -1),
            (x + w, y + h, -1, -1),
        ]:
            cv2.line(img, (cx, cy), (cx + sx * cl, cy), color, 2)
            cv2.line(img, (cx, cy), (cx, cy + sy * cl), color, 2)

        (tw, th), _ = cv2.getTextSize(label, cv2.FONT_HERSHEY_SIMPLEX, 0.42, 1)
        ty = max(th + 6, y - 4)
        cv2.rectangle(img, (x, ty - th - 5), (x + tw + 8, ty + 2), color, -1)
        cv2.putText(img, label, (x + 4, ty - 2), cv2.FONT_HERSHEY_SIMPLEX, 0.42, (10, 14, 20), 1, cv2.LINE_AA)

    def on_image(self, msg: Image):
        now = time.time()
        if now - self.last_proc_t < self.min_interval:
            return
        dt = max(1e-3, now - self.last_proc_t) if self.last_proc_t > 0 else 0.08
        self.last_proc_t = now

        try:
            bgr = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except Exception:
            return

        h, w = bgr.shape[:2]
        hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
        out = bgr.copy()

        # ROI starts below ceiling lights (y >= 0.25*h)
        y_top = int(h * 0.25)

        # 1. Guest detection: green/blue/crimson Gazebo guest shirts + skin + HOG
        guest_boxes: List[Tuple[int, int, int, int]] = []
        rects, _ = self.hog.detectMultiScale(bgr, winStride=(8, 8), padding=(8, 8), scale=1.08)
        for rx, ry, rw, rh in rects:
            if rh > 70 and (ry + rh) > y_top:
                guest_boxes.append((int(rx), int(ry), int(rw), int(rh)))

        # Seated guest shirt color masks tuned for Gazebo Floor 2 actors
        mask_shirt = (
            cv2.inRange(hsv, (42, 70, 55), (78, 255, 245))   # emerald/green guest shirts
            | cv2.inRange(hsv, (96, 85, 65), (122, 255, 245))  # royal blue guest shirts
        )
        mask_shirt[:y_top, :] = 0
        mask_shirt[int(h * 0.92):, :] = 0
        kernel = np.ones((5, 5), np.uint8)
        mask_shirt = cv2.morphologyEx(mask_shirt, cv2.MORPH_CLOSE, kernel)
        cnts, _ = cv2.findContours(mask_shirt, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        for c in cnts:
            area = cv2.contourArea(c)
            if 550 < area < 45000:
                bx, by, bw, bh = cv2.boundingRect(c)
                if 0.3 < (bw / max(1, bh)) < 2.2:
                    # Include head above shirt
                    gx = max(0, bx - 6)
                    gy = max(0, by - int(bh * 0.48))
                    gw = min(w - gx, bw + 12)
                    gh = min(h - gy, int(bh * 1.48))
                    guest_boxes.append((gx, gy, gw, gh))
        guest_boxes = self._merge_boxes(guest_boxes, 0.30)

        # 2. Dining Tables & Served Plates/Food detection (warm oak/turquoise plates/crimson/gold trays)
        mask_dining = (
            cv2.inRange(hsv, (82, 55, 70), (96, 220, 235))   # turquoise plates
            | cv2.inRange(hsv, (14, 65, 85), (26, 220, 235))   # oak dining tabletops & food
        )
        mask_dining[:int(h * 0.42), :] = 0
        mask_dining[int(h * 0.90):, :] = 0
        mask_dining = cv2.morphologyEx(mask_dining, cv2.MORPH_CLOSE, kernel)
        cnts_d, _ = cv2.findContours(mask_dining, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        dining_boxes = []
        for c in cnts_d:
            area = cv2.contourArea(c)
            if 900 < area < 65000:
                bx, by, bw, bh = cv2.boundingRect(c)
                if bw > 28 and bh > 16:
                    dining_boxes.append((bx, by, bw, bh))
        dining_boxes = self._merge_boxes(dining_boxes, 0.35)[:4]

        # 3. Luggage Cart detection (deep burgundy velvet + luggage blue/brass in corridor)
        mask_lug = cv2.inRange(hsv, (168, 95, 55), (179, 255, 220)) | cv2.inRange(hsv, (0, 110, 55), (8, 255, 200))
        mask_lug[:int(h * 0.38), :] = 0
        mask_lug[int(h * 0.90):, :] = 0
        mask_lug = cv2.morphologyEx(mask_lug, cv2.MORPH_CLOSE, kernel)
        cnts_l, _ = cv2.findContours(mask_lug, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        luggage_boxes = []
        for c in cnts_l:
            if 1100 < cv2.contourArea(c) < 55000:
                bx, by, bw, bh = cv2.boundingRect(c)
                if bw > 35 and bh > 28:
                    luggage_boxes.append((bx, by, bw, bh))
        luggage_boxes = self._merge_boxes(luggage_boxes, 0.35)[:3]

        # 4. Dark Chairs / Lounge Furniture
        mask_furn = cv2.inRange(hsv, (0, 0, 12), (180, 65, 58))
        mask_furn[:int(h * 0.42), :] = 0
        mask_furn[int(h * 0.88):, :] = 0
        cnts_f, _ = cv2.findContours(mask_furn, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        furn_boxes = []
        for c in cnts_f:
            if 1200 < cv2.contourArea(c) < 50000:
                bx, by, bw, bh = cv2.boundingRect(c)
                if bw > 30 and bh > 30:
                    furn_boxes.append((bx, by, bw, bh))
        furn_boxes = self._merge_boxes(furn_boxes, 0.35)[:4]

        guest_close = False
        projected_dets: List[Tuple[str, float, float, float, Tuple[float, float, float]]] = []
        for gx, gy, gw, gh in guest_boxes:
            dist_m = max(0.6, min(6.5, 210.0 / max(32.0, float(gh))))
            if dist_m < 1.15:
                guest_close = True
            self._draw_bracket_box(out, gx, gy, gw, gh, (238, 211, 34), f"GUEST {dist_m:.1f}m")
            projected_dets.append((f"GUEST {dist_m:.1f}m", *self._project_bbox_to_3d(gx, gy, gw, gh, dist_m, 0.90), (0.15, 0.85, 0.95)))

        for dx, dy, dw, dh in dining_boxes:
            dist_m = max(0.7, min(6.0, 145.0 / max(24.0, float(dh))))
            self._draw_bracket_box(out, dx, dy, dw, dh, (11, 185, 245), f"DINING {dist_m:.1f}m")
            projected_dets.append((f"DINING {dist_m:.1f}m", *self._project_bbox_to_3d(dx, dy, dw, dh, dist_m, 0.78), (0.96, 0.72, 0.05)))

        for lx, ly, lw, lh in luggage_boxes:
            dist_m = max(0.7, min(6.0, 175.0 / max(28.0, float(lh))))
            self._draw_bracket_box(out, lx, ly, lw, lh, (224, 64, 255), f"CART/BAG {dist_m:.1f}m")
            projected_dets.append((f"CART {dist_m:.1f}m", *self._project_bbox_to_3d(lx, ly, lw, lh, dist_m, 0.50), (0.88, 0.25, 1.00)))

        for fx, fy, fw, fh in furn_boxes:
            self._draw_bracket_box(out, fx, fy, fw, fh, (90, 130, 255), "CHAIR", alpha=0.10)

        self.fps_ema = 0.8 * self.fps_ema + 0.2 * min(20.0, 1.0 / dt)
        cv2.rectangle(out, (0, h - 28), (w, h), (12, 16, 24), -1)
        hud = f"NAMMY VISION | Guests:{len(guest_boxes)} Dining:{len(dining_boxes)} Bags:{len(luggage_boxes)} Furn:{len(furn_boxes)} | {self.active_mode}"
        cv2.putText(out, hud, (10, h - 9), cv2.FONT_HERSHEY_SIMPLEX, 0.44, (230, 244, 255), 1, cv2.LINE_AA)

        if w != self.img_w or h != self.img_h:
            self.img_w, self.img_h = int(w), int(h)
            self._rebuild_projection_cache()

        self.last_detections = projected_dets
        self.last_image_t = time.time()
        self.last_raw_bgr = bgr
        self.last_seg_bgr = out
        self.last_stamp = msg.header.stamp

        out_msg = self.bridge.cv2_to_imgmsg(out, encoding='bgr8')
        out_msg.header = msg.header
        self.seg_pub.publish(out_msg)

        self.publish_projected_camera_data(stamp=msg.header.stamp)

        sum_msg = String()
        sum_msg.data = json.dumps({
            "fps": round(self.fps_ema, 1),
            "guest_count": len(guest_boxes),
            "dining_count": len(dining_boxes),
            "luggage_count": len(luggage_boxes),
            "furniture_count": len(furn_boxes),
            "guest_in_immediate_path": bool(guest_close),
        })
        self.summary_pub.publish(sum_msg)

    def _project_bbox_to_3d(self, bx: int, by: int, bw: int, bh: int, dist_m: float, obj_z: float) -> Tuple[float, float, float]:
        """Project 2D bounding-box center to 3D `base_footprint` coordinates via pinhole geometry."""
        u_c = bx + 0.5 * bw
        v_c = by + 0.5 * bh
        x_fwd = self.cam_x + dist_m
        y_lat = ((self.cx - u_c) / max(1.0, self.fx)) * dist_m
        z_est = max(0.15, min(1.85, self.cam_z - ((v_c - self.cy) / max(1.0, self.fy)) * dist_m))
        z_blended = 0.5 * z_est + 0.5 * obj_z
        return round(x_fwd, 3), round(y_lat, 3), round(z_blended, 3)

    def _timer_publish_projected(self):
        if time.time() - self.last_image_t > 0.45:
            self.publish_projected_camera_data()

    @staticmethod
    def _build_xyzrgb_cloud(stamp, x_arr: np.ndarray, y_arr: np.ndarray, z_arr: np.ndarray, bgr_rows: np.ndarray) -> PointCloud2:
        """Build XYZRGB PointCloud2 cleanly in vectorized NumPy from BGR uint8 rows."""
        n_pts = int(x_arr.size)
        b_u32 = bgr_rows[:, 0].astype(np.uint32)
        g_u32 = bgr_rows[:, 1].astype(np.uint32)
        r_u32 = bgr_rows[:, 2].astype(np.uint32)
        rgb_u32 = (r_u32 << 16) | (g_u32 << 8) | b_u32

        arr = np.empty(n_pts, dtype=[('x', '<f4'), ('y', '<f4'), ('z', '<f4'), ('rgb', '<u4')])
        arr['x'] = x_arr
        arr['y'] = y_arr
        arr['z'] = z_arr
        arr['rgb'] = rgb_u32

        pc2 = PointCloud2()
        pc2.header = Header(frame_id="base_footprint", stamp=stamp)
        pc2.height = 1
        pc2.width = n_pts
        pc2.fields = [
            PointField(name="x", offset=0, datatype=PointField.FLOAT32, count=1),
            PointField(name="y", offset=4, datatype=PointField.FLOAT32, count=1),
            PointField(name="z", offset=8, datatype=PointField.FLOAT32, count=1),
            PointField(name="rgb", offset=12, datatype=PointField.FLOAT32, count=1),
        ]
        pc2.is_bigendian = False
        pc2.point_step = 16
        pc2.row_step = 16 * n_pts
        pc2.is_dense = True
        pc2.data = arr.tobytes()
        return pc2

    def publish_projected_camera_data(self, stamp=None):
        """
        Publish 3D camera FOV pyramid wireframe, ground-plane perspective floor camera
        image projection (`/vision/projected_points`), upright 3D frustum camera screen
        (`/vision/projected_image_cloud`), and 3D detection markers (`/vision/projected_markers`).
        """
        if stamp is None:
            stamp = self.get_clock().now().to_msg()
        ma = MarkerArray()

        half_hfov = math.atan2(0.5 * self.img_w, self.fx)
        half_vfov = math.atan2(0.5 * self.img_h, self.fy)
        tan_h = math.tan(half_hfov)
        tan_v = math.tan(half_vfov)
        scr_d = self.screen_d
        far_d = 7.20
        d_floor_near = max(1.2, (self.cam_z - self.ground_z) / max(0.05, tan_v))

        def corner_pt(dist: float, sx: float, sy: float) -> Point:
            return Point(
                x=self.cam_x + dist,
                y=sx * dist * tan_h,
                z=max(self.ground_z, self.cam_z + sy * dist * tan_v),
            )

        origin = Point(x=self.cam_x, y=self.cam_y, z=self.cam_z)
        scr_tl = corner_pt(scr_d, +1.0, +1.0)
        scr_tr = corner_pt(scr_d, -1.0, +1.0)
        scr_br = corner_pt(scr_d, -1.0, -1.0)
        scr_bl = corner_pt(scr_d, +1.0, -1.0)

        # 1. 3D Camera FOV Frustum Wireframe (chest lens -> 3D projected image screen)
        fov = Marker()
        fov.header = Header(frame_id="base_footprint", stamp=stamp)
        fov.ns = "camera_fov_frustum"
        fov.id = 1
        fov.type = Marker.LINE_LIST
        fov.action = Marker.ADD
        fov.scale.x = 0.018
        fov.color = ColorRGBA(r=0.10, g=0.90, b=1.00, a=0.82)
        fov.points = [
            origin, scr_tl, origin, scr_tr, origin, scr_br, origin, scr_bl,
            scr_tl, scr_tr, scr_tr, scr_br, scr_br, scr_bl, scr_bl, scr_tl,
        ]
        ma.markers.append(fov)

        # 2. Ground-Plane Projected FOV Border Frame (does not tint/wash out floor image pixels)
        near_fl = Point(x=self.cam_x + d_floor_near, y=d_floor_near * tan_h, z=self.ground_z + 0.005)
        near_fr = Point(x=self.cam_x + d_floor_near, y=-d_floor_near * tan_h, z=self.ground_z + 0.005)
        far_fl = Point(x=self.cam_x + far_d, y=far_d * tan_h, z=self.ground_z + 0.005)
        far_fr = Point(x=self.cam_x + far_d, y=-far_d * tan_h, z=self.ground_z + 0.005)

        gproj = Marker()
        gproj.header = Header(frame_id="base_footprint", stamp=stamp)
        gproj.ns = "camera_ground_projection"
        gproj.id = 2
        gproj.type = Marker.LINE_STRIP
        gproj.action = Marker.ADD
        gproj.scale.x = 0.025
        gproj.color = ColorRGBA(r=0.05, g=0.90, b=1.00, a=0.90)
        gproj.points = [near_fl, near_fr, far_fr, far_fl, near_fl]
        ma.markers.append(gproj)

        # 3. 3D Projected Camera Detections (1.5s auto-expiry)
        det_x, det_y, det_z, det_bgr = [], [], [], []
        dets = self.last_detections if (time.time() - self.last_image_t) < 2.0 else []
        for idx, (label, dx, dy, dz, (cr, cg, cb)) in enumerate(dets):
            mk = Marker()
            mk.header = Header(frame_id="base_footprint", stamp=stamp)
            mk.ns = "camera_detections_3d"
            mk.id = 100 + idx * 2
            mk.type = Marker.CUBE
            mk.action = Marker.ADD
            mk.lifetime = Duration(sec=1, nanosec=500000000)
            mk.pose.position.x = dx
            mk.pose.position.y = dy
            mk.pose.position.z = 0.5 * dz
            mk.pose.orientation.w = 1.0
            mk.scale.x = 0.42
            mk.scale.y = 0.42
            mk.scale.z = dz
            mk.color = ColorRGBA(r=cr, g=cg, b=cb, a=0.45)
            ma.markers.append(mk)

            tx = Marker()
            tx.header = Header(frame_id="base_footprint", stamp=stamp)
            tx.ns = "camera_detections_3d"
            tx.id = 101 + idx * 2
            tx.type = Marker.TEXT_VIEW_FACING
            tx.action = Marker.ADD
            tx.lifetime = Duration(sec=1, nanosec=500000000)
            tx.pose.position.x = dx
            tx.pose.position.y = dy
            tx.pose.position.z = dz + 0.25
            tx.scale.z = 0.20
            tx.color = ColorRGBA(r=1.0, g=1.0, b=1.0, a=0.95)
            tx.text = label
            ma.markers.append(tx)

            det_x.append(dx)
            det_y.append(dy)
            det_z.append(dz)
            det_bgr.append([int(cb * 255), int(cg * 255), int(cr * 255)])

        self.proj_marker_pub.publish(ma)

        # 4. Publish Real Camera Floor Homography (/vision/projected_points) + Upright 3D Screen (/vision/projected_image_cloud)
        raw_bgr = self.last_raw_bgr
        seg_bgr = self.last_seg_bgr
        if raw_bgr is not None and seg_bgr is not None and raw_bgr.shape[:2] == (self.img_h, self.img_w):
            g_bgr = raw_bgr[self._gnd_v, self._gnd_u]
            if det_x:
                gx = np.concatenate([self._gnd_x, np.array(det_x, dtype=np.float32)])
                gy = np.concatenate([self._gnd_y, np.array(det_y, dtype=np.float32)])
                gz = np.concatenate([self._gnd_z, np.array(det_z, dtype=np.float32)])
                gb = np.vstack([g_bgr, np.array(det_bgr, dtype=np.uint8)])
            else:
                gx, gy, gz, gb = self._gnd_x, self._gnd_y, self._gnd_z, g_bgr
            self.proj_cloud_pub.publish(self._build_xyzrgb_cloud(stamp, gx, gy, gz, gb))

            scr_small = cv2.resize(seg_bgr, (self.screen_w, self.screen_h), interpolation=cv2.INTER_AREA)
            scr_bgr = scr_small.reshape(-1, 3)
            self.proj_img_cloud_pub.publish(
                self._build_xyzrgb_cloud(stamp, self._scr_x, self._scr_y, self._scr_z, scr_bgr)
            )
        else:
            # Startup fallback cyan floor frontier until first Gazebo image frame arrives
            fb_bgr = np.tile(np.array([[255, 220, 0]], dtype=np.uint8), (self._gnd_x.size, 1))
            self.proj_cloud_pub.publish(
                self._build_xyzrgb_cloud(stamp, self._gnd_x, self._gnd_y, self._gnd_z, fb_bgr)
            )


def main():
    rclpy.init()
    node = SimHotelVisionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()

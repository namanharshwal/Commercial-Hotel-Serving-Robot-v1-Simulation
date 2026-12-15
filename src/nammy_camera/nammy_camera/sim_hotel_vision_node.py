#!/usr/bin/env python3
# Commercial Hotel Serving Robot v1 — Autonomous Gazebo & ROS 2 Simulation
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
  - /camera/image_segmented (sensor_msgs/Image, bgr8 with segmentation HUD)
  - /vision/hotel_summary   (std_msgs/String JSON parsed by RViz2 CameraPanel)
"""

import json
import time
from typing import List, Tuple

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image
from std_msgs.msg import String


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
        self.raw_sub = self.create_subscription(Image, '/camera/image_raw', self.on_image, qos_img)
        self.status_sub = self.create_subscription(String, '/hotel_service/status', self.on_status, 10)
        self.seg_pub = self.create_publisher(Image, '/camera/image_segmented', qos_img)
        self.summary_pub = self.create_publisher(String, '/vision/hotel_summary', 10)
        self.get_logger().info("SimHotelVisionNode initialized -> /camera/image_segmented & /vision/hotel_summary")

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
        for gx, gy, gw, gh in guest_boxes:
            dist_m = max(0.6, min(6.5, 210.0 / max(32.0, float(gh))))
            if dist_m < 1.15:
                guest_close = True
            self._draw_bracket_box(out, gx, gy, gw, gh, (238, 211, 34), f"GUEST {dist_m:.1f}m")

        for dx, dy, dw, dh in dining_boxes:
            dist_m = max(0.7, min(6.0, 145.0 / max(24.0, float(dh))))
            self._draw_bracket_box(out, dx, dy, dw, dh, (11, 185, 245), f"DINING {dist_m:.1f}m")

        for lx, ly, lw, lh in luggage_boxes:
            dist_m = max(0.7, min(6.0, 175.0 / max(28.0, float(lh))))
            self._draw_bracket_box(out, lx, ly, lw, lh, (224, 64, 255), f"CART/BAG {dist_m:.1f}m")

        for fx, fy, fw, fh in furn_boxes:
            self._draw_bracket_box(out, fx, fy, fw, fh, (90, 130, 255), "CHAIR", alpha=0.10)

        # Clean bottom-bar CV telemetry strip
        self.fps_ema = 0.8 * self.fps_ema + 0.2 * min(20.0, 1.0 / dt)
        cv2.rectangle(out, (0, h - 28), (w, h), (12, 16, 24), -1)
        hud = f"NAMMY VISION | Guests:{len(guest_boxes)} Dining:{len(dining_boxes)} Bags:{len(luggage_boxes)} Furn:{len(furn_boxes)} | {self.active_mode}"
        cv2.putText(out, hud, (10, h - 9), cv2.FONT_HERSHEY_SIMPLEX, 0.44, (230, 244, 255), 1, cv2.LINE_AA)

        out_msg = self.bridge.cv2_to_imgmsg(out, encoding='bgr8')
        out_msg.header = msg.header
        self.seg_pub.publish(out_msg)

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

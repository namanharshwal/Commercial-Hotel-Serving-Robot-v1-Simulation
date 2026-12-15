#!/usr/bin/env python3
# Commercial Hotel Serving Robot v1 — Autonomous Gazebo & ROS 2 Simulation
# Copyright (c) 2026 Naman Harshwal. All Rights Reserved.
# Lead Robotics, Software & Simulation Developer : Naman Harshwal <namanharshwal@gmail.com>
# Hardware, Mechanical Design & Roboroid Owner   : Rajkumar Rao
# License: Proprietary — All Rights Reserved (see LICENSE)
"""
=============================================================================
Hotel Serving Robot (Nammy Robot) - Interactive RViz Companion Control Panel
=============================================================================
Description:
  Sleek PyQt5 HUD control panel aligned side-by-side with RViz2 on DISPLAY.
  Features:
    - Real-time Simulated Chest RGB Camera HD camera stream monitor
    - Autonomous precision docking & charging controls
    - Dynamic destination point manager (automatically syncs custom tables/points)
    - "Set Current Pose as Dock" and "Add Current Pose as Point" quick buttons
    - RViz 'Publish Point' auto-integration: points clicked in RViz appear as buttons
    - Continuous service patrol missions
    - Real-time robot pose, distance to target, and active mission telemetry
    - Non-intrusive window placement: never hides or minimizes user terminals

Author: Naman Harshwal <namanharshwal@gmail.com>
Copyright (c) 2026 Naman Harshwal. All rights reserved.
=============================================================================
"""

import os
import re
import sys
import json
import subprocess
import threading
import time

from PyQt5.QtWidgets import (
    QApplication, QMainWindow, QWidget, QVBoxLayout, QHBoxLayout,
    QPushButton, QLabel, QFrame, QGroupBox, QGridLayout, QScrollArea
)
from PyQt5.QtCore import Qt, pyqtSignal, QObject, QTimer, QPoint, QSize
from PyQt5.QtGui import QFont, QColor, QImage, QPixmap
from cv_bridge import CvBridge

import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from sensor_msgs.msg import Image as RosImage


class SignalEmitter(QObject):
    status_updated = pyqtSignal(str)
    image_updated = pyqtSignal(QImage)
    destinations_updated = pyqtSignal(str)
    vision_summary_updated = pyqtSignal(str)


class RosBridge(Node):
    def __init__(self, emitter: SignalEmitter):
        super().__init__('hotel_rviz_panel_bridge')
        self.emitter = emitter
        self.bridge = CvBridge()
        self.last_img_time = 0.0
        self.last_seg_time = 0.0
        self.show_segmented = True

        self.cmd_pub = self.create_publisher(String, '/docking/command', 10)
        self.status_sub = self.create_subscription(String, '/hotel_service/status', self.status_cb, 10)
        self.dest_sub = self.create_subscription(String, '/hotel_service/destinations_list', self.dest_cb, 10)
        self.seg_sub = self.create_subscription(RosImage, '/camera/image_segmented', self.seg_image_cb, 1)
        self.raw_sub = self.create_subscription(RosImage, '/camera/image_raw', self.raw_image_cb, 1)
        self.summary_sub = self.create_subscription(String, '/vision/hotel_summary', self.vision_summary_cb, 10)

    def status_cb(self, msg: String):
        self.emitter.status_updated.emit(msg.data)

    def dest_cb(self, msg: String):
        self.emitter.destinations_updated.emit(msg.data)

    def seg_image_cb(self, msg: RosImage):
        self.last_seg_time = time.time()
        if not self.show_segmented:
            return
        self._process_image(msg)

    def raw_image_cb(self, msg: RosImage):
        # Graceful fallback: use raw feed if requested OR if segmented feed not received recently
        if self.show_segmented and (time.time() - self.last_seg_time < 2.0):
            return
        self._process_image(msg)

    def _process_image(self, msg: RosImage):
        now = time.time()
        if now - self.last_img_time < 0.05:  # ~20 FPS GUI rendering cap
            return
        self.last_img_time = now

        try:
            cv_img = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
            h, w, ch = cv_img.shape
            bytes_per_line = ch * w
            q_img = QImage(cv_img.data, w, h, bytes_per_line, QImage.Format_BGR888).copy()
            self.emitter.image_updated.emit(q_img)
        except Exception as e:
            self.get_logger().warn(f"Image decode error: {e}", throttle_duration_sec=5.0)

    def vision_summary_cb(self, msg: String):
        self.emitter.vision_summary_updated.emit(msg.data)

    def send_cmd(self, cmd_str: str):
        msg = String()
        msg.data = cmd_str
        self.cmd_pub.publish(msg)
        self.get_logger().info(f"[PANEL] Sent Command: '{cmd_str}'")


class HotelControlWindow(QMainWindow):
    def __init__(self, bridge: RosBridge, emitter: SignalEmitter):
        super().__init__()
        self.bridge = bridge
        self.emitter = emitter

        self.setWindowTitle("Nammy Hotel Control")
        # Positioned neatly on the right side of the screen
        self.setGeometry(990, 30, 285, 765)

        self.destinations = {}
        self.dest_buttons = {}

        self.init_ui()
        self.emitter.status_updated.connect(self.update_status_display)
        self.emitter.image_updated.connect(self.update_camera_display)
        self.emitter.destinations_updated.connect(self.update_destinations_list)
        self.emitter.vision_summary_updated.connect(self.update_vision_summary)

        # Cockpit window alignment timer (adjusts RViz and Panel position WITHOUT minimizing terminal)
        self.align_timer = QTimer(self)
        self.align_timer.timeout.connect(self.auto_align_cockpit)
        self.align_timer.start(3000)
        QTimer.singleShot(1000, self.auto_align_cockpit)

        # Also load initial destinations from JSON file if available
        self.load_local_destinations()

    def load_local_destinations(self):
        from ament_index_python.packages import get_package_share_directory
        json_path = os.path.join(os.path.expanduser('~'), 'nammy_sim_maps', 'hotel_destinations_gazebo.json')
        if not os.path.exists(json_path):
            json_path = os.path.join(get_package_share_directory('nammy_gazebo'), 'maps', 'hotel_destinations_gazebo.json')
        if os.path.exists(json_path):
            try:
                with open(json_path, 'r') as f:
                    data = json.load(f)
                    dest_dict = {k: {"x": v[0], "y": v[1], "yaw": v[2], "label": v[3]} for k, v in data.items()}
                    self.rebuild_destination_buttons(dest_dict)
            except Exception:
                pass

    def init_ui(self):
        self.setStyleSheet("""
            QMainWindow {
                background-color: #0b0f19;
                color: #e2e8f0;
            }
            QGroupBox {
                border: 1px solid #1e293b;
                border-radius: 6px;
                margin-top: 10px;
                padding-top: 8px;
                font-weight: bold;
                font-size: 10px;
                color: #38bdf8;
            }
            QGroupBox::title {
                subcontrol-origin: margin;
                left: 10px;
                padding: 0 4px;
            }
            QPushButton {
                background-color: #1e293b;
                color: #f8fafc;
                border: 1px solid #334155;
                border-radius: 5px;
                padding: 5px 4px;
                font-size: 10px;
                font-weight: 600;
            }
            QPushButton:hover {
                background-color: #334155;
                border-color: #38bdf8;
            }
            QPushButton:pressed {
                background-color: #0284c7;
            }
            QScrollArea {
                border: none;
                background-color: transparent;
            }
        """)

        central = QWidget()
        self.setCentralWidget(central)
        main_layout = QVBoxLayout(central)
        main_layout.setContentsMargins(6, 6, 6, 6)
        main_layout.setSpacing(5)

        # Header Title
        title_label = QLabel("NAMMY HOTEL ROBOT")
        title_label.setAlignment(Qt.AlignCenter)
        title_label.setFont(QFont("Monospace", 11, QFont.Bold))
        title_label.setStyleSheet("color: #38bdf8; margin-bottom: 0px;")
        main_layout.addWidget(title_label)

        sub_label = QLabel("Autonomous Service & Docking")
        sub_label.setAlignment(Qt.AlignCenter)
        sub_label.setFont(QFont("SansSerif", 8))
        sub_label.setStyleSheet("color: #94a3b8; margin-bottom: 1px;")
        main_layout.addWidget(sub_label)

        # 1. Live Camera Stream Monitor Box with YOLO11-SEG AI
        cam_box = QGroupBox("LIVE VISION (YOLO11-SEG AI)")
        cam_layout = QVBoxLayout(cam_box)
        cam_layout.setContentsMargins(4, 6, 4, 4)
        cam_layout.setSpacing(3)

        self.cam_label = QLabel()
        self.cam_label.setAlignment(Qt.AlignCenter)
        self.cam_label.setFixedSize(268, 140)
        self.cam_label.setStyleSheet("background-color: #020617; border: 1px solid #1e293b; border-radius: 4px; color: #64748b; font-size: 10px;")
        self.cam_label.setText("📷 INITIALIZING YOLO11-SEG...")
        cam_layout.addWidget(self.cam_label)

        # Vision mode toggle and status badge
        vis_row = QHBoxLayout()
        vis_row.setSpacing(4)

        self.seg_toggle_btn = QPushButton("👁️ AI Seg Feed")
        self.seg_toggle_btn.setStyleSheet("background-color: #0369a1; color: #e0f2fe; border: 1px solid #38bdf8; font-size: 9px; padding: 2px 4px; border-radius: 3px; font-weight: bold;")
        self.seg_toggle_btn.clicked.connect(self.toggle_vision_feed)
        vis_row.addWidget(self.seg_toggle_btn)

        self.vision_badge = QLabel("🟢 YOLO11 AI")
        self.vision_badge.setAlignment(Qt.AlignCenter)
        self.vision_badge.setFont(QFont("Monospace", 8, QFont.Bold))
        self.vision_badge.setStyleSheet("background-color: #064e3b; color: #6ee7b7; border: 1px solid #10b981; border-radius: 3px; padding: 2px 4px;")
        vis_row.addWidget(self.vision_badge)
        cam_layout.addLayout(vis_row)

        self.vision_summary_label = QLabel("👥 Guests: 0 | 🍽️ Dining: 0 | 🧳 Luggage: 0")
        self.vision_summary_label.setAlignment(Qt.AlignCenter)
        self.vision_summary_label.setFont(QFont("Monospace", 7))
        self.vision_summary_label.setStyleSheet("color: #94a3b8; padding: 1px;")
        cam_layout.addWidget(self.vision_summary_label)

        main_layout.addWidget(cam_box)

        # 2. Telemetry & Live Status Box
        status_box = QGroupBox("MISSION TELEMETRY")
        status_layout = QVBoxLayout(status_box)
        status_layout.setContentsMargins(6, 8, 6, 6)
        status_layout.setSpacing(3)

        self.badge_label = QLabel("DOCKED (CHARGING)")
        self.badge_label.setAlignment(Qt.AlignCenter)
        self.badge_label.setFont(QFont("Monospace", 9, QFont.Bold))
        self.badge_label.setStyleSheet("background-color: #064e3b; color: #34d399; border-radius: 4px; padding: 3px;")
        status_layout.addWidget(self.badge_label)

        self.telemetry_label = QLabel("Pose: (0.00, 0.00)\nTarget: DOCK\nDist: 0.00m")
        self.telemetry_label.setAlignment(Qt.AlignLeft)
        self.telemetry_label.setFont(QFont("Monospace", 8))
        self.telemetry_label.setStyleSheet("color: #94a3b8; padding: 2px;")
        status_layout.addWidget(self.telemetry_label)
        main_layout.addWidget(status_box)

        # 3. Charging Dock & Pose Management Box
        dock_box = QGroupBox("CHARGING DOCK & POSES")
        dock_layout = QVBoxLayout(dock_box)
        dock_layout.setContentsMargins(6, 8, 6, 6)
        dock_layout.setSpacing(4)

        self.dock_btn = QPushButton("⚡ RETURN TO DOCK (HOME)")
        self.dock_btn.setStyleSheet("background-color: #065f46; color: #a7f3d0; border: 1px solid #059669; font-weight: bold; padding: 6px;")
        self.dock_btn.clicked.connect(lambda: self.bridge.send_cmd("dock"))
        dock_layout.addWidget(self.dock_btn)

        dock_row = QHBoxLayout()
        dock_row.setSpacing(4)

        set_dock_btn = QPushButton("📍 Set Start as Dock")
        set_dock_btn.setToolTip("Record current robot position as Home Dock")
        set_dock_btn.setStyleSheet("background-color: #0f766e; color: #ccfbf1; border: 1px solid #14b8a6;")
        set_dock_btn.clicked.connect(lambda: self.bridge.send_cmd("set_dock"))
        dock_row.addWidget(set_dock_btn)

        add_pose_btn = QPushButton("➕ Add Current Pose")
        add_pose_btn.setToolTip("Add current robot position as a new service destination")
        add_pose_btn.setStyleSheet("background-color: #1e3a8a; color: #bfdbfe; border: 1px solid #3b82f6;")
        add_pose_btn.clicked.connect(lambda: self.bridge.send_cmd("add_current_pose"))
        dock_row.addWidget(add_pose_btn)

        dock_layout.addLayout(dock_row)

        self.undock_btn = QPushButton("🚀 UNDOCK / STEP OUT (0.40m)")
        self.undock_btn.setStyleSheet("background-color: #1e293b; color: #93c5fd; border: 1px solid #334155;")
        self.undock_btn.clicked.connect(lambda: self.bridge.send_cmd("undock"))
        dock_layout.addWidget(self.undock_btn)
        main_layout.addWidget(dock_box)

        # 4. Customizable Room & Table Destinations Box (Scrollable)
        self.service_box = QGroupBox("HOTEL DESTINATIONS (CUSTOMIZABLE)")
        serv_box_layout = QVBoxLayout(self.service_box)
        serv_box_layout.setContentsMargins(4, 8, 4, 4)
        serv_box_layout.setSpacing(3)

        self.scroll_area = QScrollArea()
        self.scroll_area.setWidgetResizable(True)
        self.scroll_area.setMaximumHeight(140)

        self.grid_container = QWidget()
        self.dest_grid = QGridLayout(self.grid_container)
        self.dest_grid.setContentsMargins(2, 2, 2, 2)
        self.dest_grid.setSpacing(4)
        self.scroll_area.setWidget(self.grid_container)
        serv_box_layout.addWidget(self.scroll_area)

        patrol_btn = QPushButton("🔄 Patrol All Tables")
        patrol_btn.setStyleSheet("background-color: #581c87; color: #e9d5ff; border: 1px solid #7e22ce; padding: 4px;")
        patrol_btn.clicked.connect(lambda: self.bridge.send_cmd("patrol"))
        serv_box_layout.addWidget(patrol_btn)
        main_layout.addWidget(self.service_box)

        # 5. Mission Safety & Actions Box
        safety_box = QGroupBox("MISSION ACTIONS")
        safety_layout = QVBoxLayout(safety_box)
        safety_layout.setContentsMargins(6, 8, 6, 6)
        safety_layout.setSpacing(4)

        clear_btn = QPushButton("🧹 Clear Custom Points")
        clear_btn.setToolTip("Reset to standard default hotel tables")
        clear_btn.clicked.connect(lambda: self.bridge.send_cmd("clear_custom"))
        safety_layout.addWidget(clear_btn)

        stop_btn = QPushButton("🛑 EMERGENCY HALT")
        stop_btn.setStyleSheet("""
            QPushButton {
                background-color: #881337;
                color: #fecdd3;
                border: 1px solid #e11d48;
                font-weight: bold;
                padding: 7px;
                font-size: 10px;
            }
            QPushButton:hover {
                background-color: #9f1239;
            }
        """)
        stop_btn.clicked.connect(lambda: self.bridge.send_cmd("stop"))
        safety_layout.addWidget(stop_btn)
        main_layout.addWidget(safety_box)

        main_layout.addStretch()

        # Footer Attribution
        footer = QLabel("Naman Harshwal © 2026")
        footer.setAlignment(Qt.AlignCenter)
        footer.setFont(QFont("SansSerif", 7))
        footer.setStyleSheet("color: #475569;")
        main_layout.addWidget(footer)

    def update_destinations_list(self, json_str: str):
        """Handle incoming dynamic destinations from /hotel_service/destinations_list."""
        try:
            dest_dict = json.loads(json_str)
            self.rebuild_destination_buttons(dest_dict)
        except Exception:
            pass

    def rebuild_destination_buttons(self, dest_dict: dict):
        """Rebuild destination grid buttons dynamically."""
        # Clear existing buttons in grid
        for i in reversed(range(self.dest_grid.count())):
            item = self.dest_grid.itemAt(i)
            if item.widget():
                item.widget().deleteLater()

        self.destinations = dest_dict
        row, col = 0, 0
        for key, info in dest_dict.items():
            if key == "dock":
                continue

            label = info.get("label", key)
            btn = QPushButton(label)
            btn.setToolTip(f"Go to {label} at ({info.get('x', 0):.2f}, {info.get('y', 0):.2f})")
            # Bind closure
            btn.clicked.connect(lambda checked, k=key: self.bridge.send_cmd(k))

            self.dest_grid.addWidget(btn, row, col)
            col += 1
            if col >= 2:
                col = 0
                row += 1

    def toggle_vision_feed(self):
        """Toggle between YOLO11 AI segmentation feed and raw camera feed."""
        self.bridge.show_segmented = not self.bridge.show_segmented
        if self.bridge.show_segmented:
            self.seg_toggle_btn.setText("👁️ AI Seg Feed")
            self.seg_toggle_btn.setStyleSheet("background-color: #0369a1; color: #e0f2fe; border: 1px solid #38bdf8; font-size: 9px; padding: 2px 4px; border-radius: 3px; font-weight: bold;")
        else:
            self.seg_toggle_btn.setText("📷 Raw Camera")
            self.seg_toggle_btn.setStyleSheet("background-color: #334155; color: #cbd5e1; border: 1px solid #64748b; font-size: 9px; padding: 2px 4px; border-radius: 3px; font-weight: bold;")

    def update_vision_summary(self, summary_json_str: str):
        """Update live AI detection counts and status badge."""
        try:
            data = json.loads(summary_json_str)
            fps = data.get('fps', 0.0)
            guests = data.get('guest_count', 0)
            dining = data.get('dining_count', 0)
            luggage = data.get('luggage_count', 0)
            furn = data.get('furniture_count', 0)
            alert = data.get('guest_in_immediate_path', False)

            if alert:
                self.vision_badge.setText("⚠️ GUEST ALERT")
                self.vision_badge.setStyleSheet("background-color: #7f1d1d; color: #fecaca; border: 1px solid #ef4444; border-radius: 3px; font-weight: bold; font-size: 8px; padding: 2px 4px;")
            else:
                self.vision_badge.setText(f"🟢 YOLO11 ({fps:.0f} FPS)")
                self.vision_badge.setStyleSheet("background-color: #064e3b; color: #6ee7b7; border: 1px solid #10b981; border-radius: 3px; font-weight: bold; font-size: 8px; padding: 2px 4px;")

            self.vision_summary_label.setText(f"👥 {guests} Guests | 🍽️ {dining} Dining | 🧳 {luggage} Bags | 🪑 {furn} Furn")
        except Exception:
            pass

    def update_camera_display(self, q_img: QImage):
        """Paint incoming camera frame onto the live HUD monitor."""
        pixmap = QPixmap.fromImage(q_img).scaled(
            268, 140, Qt.KeepAspectRatio, Qt.SmoothTransformation
        )
        self.cam_label.setPixmap(pixmap)

    def update_status_display(self, text: str):
        # Format: Status: <state> | Dest: <dest> | Pose: (x,y) | Dist: <d>m
        parts = text.split(" | ")
        state_str = "IDLE"
        dest_str = "DOCK"
        pose_str = "(0.00, 0.00)"
        dist_str = ""

        for p in parts:
            if p.startswith("Status:"):
                state_str = p.replace("Status:", "").strip()
            elif p.startswith("Dest:"):
                dest_str = p.replace("Dest:", "").strip()
            elif p.startswith("Pose:"):
                pose_str = p.replace("Pose:", "").strip()
            elif p.startswith("Dist:"):
                dist_str = p.replace("Dist:", "").strip()

        # Update Badge Color
        if state_str == "DOCKED":
            self.badge_label.setText("⚡ DOCKED (CHARGING)")
            self.badge_label.setStyleSheet("background-color: #064e3b; color: #34d399; border-radius: 4px; padding: 3px;")
        elif state_str in ("NAVIGATING", "RETURNING_HOME", "FINE_DOCKING"):
            self.badge_label.setText(f"🚀 {state_str}")
            self.badge_label.setStyleSheet("background-color: #78350f; color: #fde68a; border-radius: 4px; padding: 3px;")
        elif state_str == "PAUSED":
            self.badge_label.setText("🛑 PAUSED / STOPPED")
            self.badge_label.setStyleSheet("background-color: #881337; color: #fecdd3; border-radius: 4px; padding: 3px;")
        else:
            self.badge_label.setText(f"✓ {state_str}")
            self.badge_label.setStyleSheet("background-color: #1e3a8a; color: #93c5fd; border-radius: 4px; padding: 3px;")

        self.telemetry_label.setText(f"Pose: {pose_str}\nTarget: {dest_str}\nDist: {dist_str if dist_str else '0.00m'}")

    def auto_align_cockpit(self):
        """Neatly positions RViz2 and Hotel Control Panel side-by-side WITHOUT minimizing user terminals."""
        try:
            output = subprocess.check_output(['xwininfo', '-root', '-tree'], env={'DISPLAY': ':1'}, timeout=2.0).decode('utf-8')
            for line in output.splitlines():
                # Align RViz main window to left side (width: 970px)
                if 'navigation.rviz' in line and ' - RViz' in line:
                    m = re.search(r'(0x[0-9a-fA-F]+)', line)
                    if m:
                        wid = int(m.group(1), 16)
                        try:
                            from PyQt5.QtGui import QWindow
                            w = QWindow.fromWinId(wid)
                            w.setPosition(QPoint(0, 30))
                            w.resize(QSize(980, 765))
                        except Exception:
                            pass

            # Dock Hotel Control panel firmly at right edge (width: 290px)
            self.move(985, 30)
            self.resize(290, 765)
        except Exception:
            pass


def main():
    rclpy.init()
    app = QApplication(sys.argv)

    emitter = SignalEmitter()
    bridge = RosBridge(emitter)

    # Spin ROS in background thread
    ros_thread = threading.Thread(target=rclpy.spin, args=(bridge,), daemon=True)
    ros_thread.start()

    window = HotelControlWindow(bridge, emitter)
    window.show()

    exit_code = app.exec_()
    rclpy.shutdown()
    sys.exit(exit_code)


if __name__ == '__main__':
    main()

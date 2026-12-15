#!/usr/bin/env python3
# Commercial Hotel Serving Robot v1 — Autonomous Gazebo & ROS 2 Simulation
# Copyright (c) 2026 Naman Harshwal. All Rights Reserved.
# Lead Robotics, Software & Simulation Developer : Naman Harshwal <namanharshwal@gmail.com>
# Hardware, Mechanical Design & Roboroid Owner   : Rajkumar Rao
# License: Proprietary — All Rights Reserved (see LICENSE)
"""
Simulation Audio & Announcement Player Node for Commercial Hotel Serving Robot v1.
Plays local ROS chime cues via standard desktop audio (paplay / aplay / pygame) and logs announcements cleanly.
"""

import os
import shutil
import subprocess
import threading
import rclpy
from rclpy.node import Node
from std_msgs.msg import String, Float32, Bool
from geometry_msgs.msg import Twist
from ament_index_python.packages import get_package_share_directory


class AudioPlayerNode(Node):
    def __init__(self):
        super().__init__('audio_player_node')
        self.declare_parameter('default_volume', 0.85)
        self.declare_parameter('enable_tts', True)
        self.declare_parameter('sounds_dir', '')

        self.volume = float(self.get_parameter('default_volume').value)
        self.enable_tts = bool(self.get_parameter('enable_tts').value)
        s_dir = str(self.get_parameter('sounds_dir').value).strip()
        if not s_dir:
            s_dir = os.path.join(get_package_share_directory('nammy_audio'), 'sounds')
        self.sounds_dir = s_dir

        self.status_pub = self.create_publisher(String, 'nammy/audio/status', 10)
        self.create_subscription(String, 'nammy/audio/play', self._on_play, 10)
        self.create_subscription(String, 'nammy/audio/speak', self._on_speak, 10)
        self.create_subscription(Float32, 'nammy/audio/volume', self._on_volume, 10)
        self.create_subscription(String, 'nammy/touch_button/event', self._on_touch_event, 10)
        self.create_subscription(Bool, 'emergency_stop', self._on_estop, 10)
        self.create_subscription(String, 'hotel_service/status', self._on_hotel_status, 10)
        self.create_subscription(Bool, 'vision/guest_proximity_alert', self._on_guest_proximity, 10)
        self.create_subscription(Twist, 'cmd_vel', self._on_cmd_vel, 10)
        self.create_subscription(String, 'nammy/voice/transcript', self._on_voice_activity, 10)
        self.get_logger().info(f"[SIM AUDIO] Simulation Audio Player active (sounds_dir={self.sounds_dir})")

    def _play_async(self, wav_path: str):
        if not os.path.isfile(wav_path):
            return
        pa_vol = int(max(0.0, min(1.0, self.volume)) * 65536)
        if shutil.which("paplay"):
            subprocess.Popen(["paplay", f"--volume={pa_vol}", wav_path], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        elif shutil.which("aplay"):
            subprocess.Popen(["aplay", "-q", wav_path], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)

    def _on_play(self, msg: String):
        cue = msg.data.strip().lower().replace(".wav", "")
        wav_path = os.path.join(self.sounds_dir, f"{cue}.wav")
        threading.Thread(target=self._play_async, args=(wav_path,), daemon=True).start()
        st = String()
        st.data = f"PLAYED:{cue}"
        self.status_pub.publish(st)

    def _on_speak(self, msg: String):
        if self.enable_tts:
            self.get_logger().info(f"[SIM TTS] Announcement: '{msg.data.strip()}'")
            st = String()
            st.data = f"SPOKE:{msg.data.strip()[:60]}"
            self.status_pub.publish(st)

    def _on_volume(self, msg: Float32):
        self.volume = max(0.0, min(1.0, float(msg.data)))

    def _on_touch_event(self, msg: String):
        if "TAP" in msg.data.upper():
            self._play_async(os.path.join(self.sounds_dir, "touch_confirm.wav"))

    def _on_estop(self, msg: Bool):
        if msg.data:
            self._play_async(os.path.join(self.sounds_dir, "estop.wav"))

    def _on_hotel_status(self, msg: String):
        pass

    def _on_guest_proximity(self, msg: Bool):
        pass

    def _on_cmd_vel(self, msg: Twist):
        pass

    def _on_voice_activity(self, msg: String):
        pass


def main(args=None):
    rclpy.init(args=args)
    node = AudioPlayerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()

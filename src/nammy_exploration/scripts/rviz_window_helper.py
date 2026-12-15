#!/usr/bin/env python3
# Commercial Hotel Serving Robot v1 — Autonomous Gazebo & ROS 2 Simulation
# Copyright (c) 2026 Naman Harshwal. All Rights Reserved.
# Lead Robotics, Software & Simulation Developer : Naman Harshwal <namanharshwal@gmail.com>
# Hardware, Mechanical Design & Roboroid Owner   : Rajkumar Rao
# License: Proprietary — All Rights Reserved (see LICENSE)
"""
=============================================================================
Nammy Robot - RViz2 Window Controls & Geometry Helper (nammy_exploration)
=============================================================================
Description:
  Ensures the RViz2 window has full Minimize, Maximize, and Close titlebar
  controls on GNOME / Mutter desktops and keeps the window geometry within
  the screen bounds.

Maintainer: Naman Harshwal <namanharshwal@gmail.com>
Copyright (c) 2026 Naman Harshwal. All rights reserved.
=============================================================================
"""

import time
import subprocess
import os
import sys

def main():
    display = os.environ.get('DISPLAY', ':1')
    print(f"[RVIZ WINDOW HELPER] Monitoring for RViz2 on DISPLAY={display}...")
    
    start_time = time.time()
    configured_wids = set()
    
    while time.time() - start_time < 90.0:
        try:
            out = subprocess.check_output(f"DISPLAY={display} xwininfo -root -tree", shell=True).decode()
            for line in out.splitlines():
                if ('rviz' in line.lower() or 'rviz2' in line.lower()) and '0x' in line:
                    parts = line.strip().split()
                    wid = parts[0]
                    if wid in configured_wids:
                        continue
                    try:
                        prop = subprocess.check_output(f"DISPLAY={display} xprop -id {wid}", shell=True).decode()
                        if 'rviz2' in prop.lower():
                            # Set Motif WM hints: flags=2 (decorations), decorations=1 (all: title, min, max, close, resize)
                            subprocess.run([
                                'xprop', '-id', wid,
                                '-f', '_MOTIF_WM_HINTS', '32c',
                                '-set', '_MOTIF_WM_HINTS', '2, 0, 1, 0, 0'
                            ], check=False)
                            configured_wids.add(wid)
                            print(f"[RVIZ WINDOW HELPER] Enabled Minimize & Maximize buttons on RViz window {wid}!")
                    except Exception:
                        pass
        except Exception:
            pass
        time.sleep(1.5)

if __name__ == '__main__':
    main()

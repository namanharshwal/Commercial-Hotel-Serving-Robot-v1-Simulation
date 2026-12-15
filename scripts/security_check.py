#!/usr/bin/env python3
# Commercial Hotel Serving Robot v1 — Autonomous Gazebo & ROS 2 Simulation
# Copyright (c) 2026 Naman Harshwal. All Rights Reserved.
# Lead Robotics, Software & Simulation Developer : Naman Harshwal <namanharshwal@gmail.com>
# Hardware, Mechanical Design & Roboroid Owner   : Rajkumar Rao
# License: Proprietary — All Rights Reserved (see LICENSE)
"""
Static Security, Privacy & License Hygiene Audit for the Simulation Repository.
Verifies:
  1. Zero credentials, PATs, private keys, or secrets
  2. Zero hardcoded workstation user paths (/home/<username>)
  3. Zero physical hardware configurations, serial ports, GPIO pins, or firmware leaks
  4. Valid copyright & attribution notices across source files
"""

import os
import re
import sys

REPO_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))

SECRET_PATTERNS = [
    r"ghp_[A-Za-z0-9]{20,}",
    r"github_pat_[A-Za-z0-9_]{20,}",
    r"AIza[0-9A-Za-z\-_]{35}",
    r"-----BEGIN (RSA |EC |OPENSSH )?PRIVATE KEY-----",
]

FORBIDDEN_HARDWARE_TERMS = [
    r"/dev/tty(USB|ACM)",
    r"/dev/nammy_esp32",
    r"\besp32\b",
    r"\bsmartelex\b",
    r"\bat120\b",
    r"\bydlidar\b",
    r"\bbno055\b",
    r"\bina260\b",
    r"\bgold-601",
    r"\bsococo\b",
    r"\bplatformio\b",
    r"\bms912x\b",
    r"\broboroid india\b",
    r"apache-2\.0",
    r"/home/roboroid",
    r"/home/comppoint",
    r"raj_sir_",
]

SKIP_DIRS = {".git", "build", "install", "log", "_verify_ws", "__pycache__", "docs/media"}


def main() -> int:
    issues = []
    files_checked = 0

    for cur_dir, dirs, fns in os.walk(REPO_ROOT):
        rel_dir = os.path.relpath(cur_dir, REPO_ROOT).replace("\\", "/")
        dirs[:] = [d for d in dirs if d not in {".git", "build", "install", "log", "_verify_ws", "__pycache__"}]
        if rel_dir.startswith("docs/media") or rel_dir.startswith("src/nammy_description/meshes"):
            continue

        for fn in fns:
            fp = os.path.join(cur_dir, fn)
            rel_fp = os.path.relpath(fp, REPO_ROOT).replace("\\", "/")
            ext = os.path.splitext(fn)[1].lower()
            if ext in {".png", ".jpg", ".jpeg", ".webp", ".mp4", ".wav", ".pgm", ".stl", ".dae", ".obj", ".mtl"}:
                continue

            files_checked += 1
            txt = open(fp, encoding="utf-8", errors="ignore").read()

            for pat in SECRET_PATTERNS:
                if re.search(pat, txt):
                    issues.append(f"[SECRET] {rel_fp}: matched {pat}")

            # Skip self pattern table inside security_check.py
            if rel_fp != "scripts/security_check.py":
                for hpat in FORBIDDEN_HARDWARE_TERMS:
                    if re.search(hpat, txt, re.IGNORECASE):
                        issues.append(f"[HYGIENE] {rel_fp}: unexpected reference '{hpat}'")

            if ext in {".py", ".cpp", ".hpp", ".sh", ".xacro", ".sdf"} and rel_fp not in {"LICENSE", "NOTICE"}:
                if "Naman Harshwal" not in txt or "Rajkumar Rao" not in txt:
                    issues.append(f"[COPYRIGHT] {rel_fp}: missing Naman Harshwal / Rajkumar Rao attribution")

    print(f"Security & Hygiene Audit scanned {files_checked} files.")
    if issues:
        for i in issues:
            print("  ERROR:", i)
        return 1
    print("ALL SECURITY, NO-HARDWARE, NO-HARDCODED-PATH & COPYRIGHT CHECKS PASSED CLEANLY!")
    return 0


if __name__ == "__main__":
    sys.exit(main())

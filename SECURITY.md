# Security Policy & Hardening Guide

**Project:** Commercial Hotel Serving Robot v1 — Autonomous Simulation Platform  
**Software & Simulation Developer:** Naman Harshwal (`namanharshwal@gmail.com`)  
**Hardware, Design Engineer & Roboroid Owner:** Rajkumar Rao  
**License:** Proprietary — All Rights Reserved ([`LICENSE`](LICENSE))

---

## 1. Security Scope & Architecture

This repository distributes **software-only ROS 2 Jazzy & Gazebo Harmonic simulation packages**. All proprietary hardware configurations, embedded firmware, driver modules, real-robot calibration keys, and physical device interfaces are strictly excluded by design.

The simulation platform applies a **Defense-in-Depth** software security model:

| Security Layer | Control Implemented | Verification Mechanism |
| :--- | :--- | :--- |
| **Supply Chain & Repo Hygiene** | Zero embedded credentials, tokens, private keys, or host user paths | [`scripts/security_check.py`](scripts/security_check.py) |
| **Hardware Isolation** | Purely simulated sensors, actuators, virtual battery & virtual obstacle nodes | Automated static exclusion audit |
| **ROS 2 Middleware Isolation** | Scoped `ROS_DOMAIN_ID` namespace separation + optional SROS2 DDS-Security | `ROS_DOMAIN_ID` & `ROS_SECURITY_ENABLE` |
| **Host Least Privilege** | Non-root user execution (`sudo` restricted strictly to `apt` installation) | Checked in setup scripts |
| **Asset Provenance** | Local URDF/meshes bundled; Fuel environment models fetched from official `fuel.gazebosim.org` | [`scripts/download_gazebo_assets.sh`](scripts/download_gazebo_assets.sh) |

---

## 2. Automated Repository Security Audit

Before any commit or deployment on another Ubuntu 24.04 system, run the built-in static audit script:

```bash
python3 scripts/security_check.py
```

The checker scans every tracked file in `src/`, `maps/`, `scripts/`, `docs/`, and root configuration files to verify:
1. No hardcoded personal workstation paths (`/home/<username>`) exist anywhere.
2. No API tokens, passwords, private keys, or credential headers exist anywhere.
3. No physical hardware drivers, serial device mappings, or embedded firmware configs exist in the simulation tree.
4. Proprietary copyright and attribution notices (`Naman Harshwal` & `Rajkumar Rao`) are preserved cleanly.

---

## 3. Optional SROS2 Simulation Network Security

When running multi-machine or shared LAN simulations on Ubuntu 24.04, isolate and optionally encrypt ROS 2 DDS discovery traffic:

```bash
export ROS_DOMAIN_ID=42
export ROS_LOCALHOST_ONLY=1   # Recommended for single-PC Intel i5 Ubuntu simulation
```

For multi-host evaluation using DDS-Security (PKI + AES-GCM wire encryption), initialize a local workspace keystore via standard `ros2 security`:

```bash
mkdir -p ~/nammy_sim_keystore
ros2 security create_keystore ~/nammy_sim_keystore
export ROS_SECURITY_KEYSTORE=~/nammy_sim_keystore
export ROS_SECURITY_ENABLE=true
export ROS_SECURITY_STRATEGY=Enforce
```

---

## 4. Reporting a Vulnerability

If you discover a security concern, path traversal bug, unsafe default, or unintended disclosure within this simulation repository, report it privately prior to public disclosure:

- **Security Contact:** Naman Harshwal — `namanharshwal@gmail.com`
- **Subject Line:** `[SECURITY] Commercial-Hotel-Serving-Robot-v1-Simulation`
- **Include:** Affected file path, reproduction steps, and impact summary.

---

*Copyright (c) 2026 Naman Harshwal. All Rights Reserved. | Hardware, Design & Roboroid Owner: Rajkumar Rao.*

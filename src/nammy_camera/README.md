<!--
  Commercial Hotel Serving Robot v1 — Autonomous Gazebo & ROS 2 Simulation
  Copyright (c) 2026 Naman Harshwal. All Rights Reserved.
  Lead Robotics, Software & Simulation Developer : Naman Harshwal <namanharshwal@gmail.com>
  Hardware, Mechanical Design & Roboroid Owner   : Rajkumar Rao
  License: Proprietary — All Rights Reserved (see LICENSE)
-->

<div align="center">

[← Root README](../../README.md) · [Math & Physics](../../docs/MATHEMATICS_AND_PHYSICS.md) · [Architecture](../../docs/ARCHITECTURE.md) · [Real vs. Simulation](../../docs/REAL_VS_SIMULATION.md)

</div>

---

# `nammy_camera` — Chest Vision AI, Guest Segmentation & Distance HUD

| Package Metadata | Specification |
| :--- | :--- |
| **ROS 2 Package** | `nammy_camera` |
| **Build Type** | `ament_python` |
| **Subsystem Layer** | Perception — Monocular RGB Guest, Dining & Luggage Cart Vision |
| **Primary Node** | `sim_hotel_vision_node` (`~13 Hz` CPU cap) |
| **Output Topics** | `/camera/image_segmented` (`Image`) · `/vision/hotel_summary` (`String` JSON) |

---

## 1. Plain-English Overview & Hospitality Role

Ankle-height laser beams detect solid obstacles, yet cannot tell apart a standing hotel guest, a dining table, and a rolling bellhop trolley. **`nammy_camera`** processes chest-mounted video (`z = 1.312 m`) to identify guests, dining surfaces, seating furniture, and luggage carts visually, estimate distance in meters, overlay live diagnostic HUD brackets inside RViz2 (`CameraPanel`), and flag nearby guests (`< 1.15 m`) so hospitality lighting reacts politely.

---

## 2. Vision Inference Pipeline

```mermaid
flowchart LR
    RAW["/camera/image_raw (640x480 RGB, BEST_EFFORT)"] --> RATE["~13 Hz Frame Cap (0.075 s)"]
    RATE --> HOG["OpenCV HOG + Linear SVM (Standing Guests)"]
    RATE --> HSV["ROI Below Ceiling Lights -> HSV Color + 5x5 Morph Close"]
    HOG --> NMS["IoU Non-Maximum Suppression (Threshold <= 0.35)"]
    HSV --> NMS
    NMS --> DIST["Pinhole Distance Projection (Z = K / h_px)"]
    DIST -->|"/camera/image_segmented + /vision/hotel_summary"| RVIZ["RViz2 C++ CameraPanel & LED Controller"]
```

---

## 3. Real Physical Robot vs. Simulation Equivalence

| Element | Real Physical Serving Robot | Simulation (`nammy_camera`) |
| :--- | :--- | :--- |
| **Camera Stream** | Wide-angle torso USB/MIPI color sensor | Gazebo OGRE2 pinhole RGB camera (`camera_optical_frame`) |
| **Detection Node** | Same OpenCV HOG + HSV + NMS computer vision binary | Identical `sim_hotel_vision_node` consuming `/camera/image_raw` |
| **Operator HUD** | Segmented bounding overlay & structured JSON counts | Same `/camera/image_segmented` & `/vision/hotel_summary` contracts |

---

## 4. Detection Merging & Pinhole Distance Math (`sim_hotel_vision_node.py`)

### 4.1 Intersection-over-Union Non-Maximum Suppression (`IoU`)
Overlapping detection boxes $A$ and $B$ are merged/pruned cleanly whenever overlap exceeds threshold `0.35`:

$$\text{IoU}(A, B) = \frac{\operatorname{Area}(A \cap B)}{\operatorname{Area}(A \cup B)} \qquad (\text{suppress secondary candidate if } \text{IoU} > 0.35)$$

### 4.2 Monocular Pinhole Metric Distance Estimation
Using calibrated pinhole focal-height constant $K_{\text{class}} = f_y \cdot H_{\text{real}}$ against pixel box height $h_{\text{px}}$:

$$Z_{\text{class}} \approx \frac{K_{\text{class}}}{h_{\text{px}}} \implies \begin{cases}
Z_{\text{guest}} \approx \dfrac{210.0}{h_{\text{px}}}\ \text{m} & (\text{proximity alert when } Z_{\text{guest}} < 1.15\ \text{m}) \\
Z_{\text{dining}} \approx \dfrac{145.0}{h_{\text{px}}}\ \text{m} & (\text{tables & plated dishes}) \\
Z_{\text{cart}} \approx \dfrac{175.0}{h_{\text{px}}}\ \text{m} & (\text{corridor luggage carts})
\end{cases}$$

---

## 5. Package Structure & ROS 2 Interfaces

| File / Topic | Type / Role | Details |
| :--- | :---: | :--- |
| `nammy_camera/sim_hotel_vision_node.py` | Console Executable | `sim_hotel_vision_node` (`BEST_EFFORT`, `depth=1`) |
| `/camera/image_raw` | Subscribed (`Image`) | Input torso camera frames from `ros_gz_bridge` |
| `/hotel_service/status` | Subscribed (`String`) | Displays live shift state inside HUD banner |
| `/camera/image_segmented` | Published (`Image`) | Bracket-annotated RGB video stream |
| `/vision/hotel_summary` | Published (`String`) | JSON counts, proximity flags & EMA frame rate |
| `/camera/camera_info` *(v2)* | Subscribed (`CameraInfo`) | Live pinhole intrinsics $(f_x, f_y, c_x, c_y)$ for 3D AR back-projection |
| `/vision/projected_markers` *(v2)* | Published (`MarkerArray`) | Wireframe 3D camera frustum rays & floating detection tags in RViz2 |
| `/vision/projected_points` *(v2)* | Published (`PointCloud2`) | Floor-projected RGB camera feed strip on the active floor plane |
| `/vision/projected_image_cloud` *(v2)* | Published (`PointCloud2`) | True-color floating 3D AR camera projection screen in `navigation_v2.rviz` |

---

## 6. Launch & Verification Commands

```bash
# Run vision segmentation node standalone during an active Gazebo session
ros2 run nammy_camera sim_hotel_vision_node --ros-args -p use_sim_time:=true
```

---

<div align="center">

**Copyright © 2026 Naman Harshwal. All Rights Reserved.**  
*Software, Autonomy & Simulation Developer: **Naman Harshwal*** · *Hardware, Design Engineer & Owner of Roboroid: **Rajkumar Rao***

</div>

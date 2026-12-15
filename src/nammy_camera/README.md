<!--
  Commercial Hotel Serving Robot v1 — Autonomous Gazebo & ROS 2 Simulation
  Copyright (c) 2026 Naman Harshwal. All Rights Reserved.
  Lead Robotics, Software & Simulation Developer : Naman Harshwal <namanharshwal@gmail.com>
  Hardware, Mechanical Design & Roboroid Owner   : Rajkumar Rao
  License: Proprietary — All Rights Reserved (see LICENSE)
-->

# `nammy_camera` — Chest Vision AI, Guest Segmentation & Distance Estimation

> **Plain-English Summary (For Zero Robotics Background):**  
> Lasers at ankle height can see walls and table legs, but they cannot recognize **who** or **what** is standing in a hotel lobby. **`nammy_camera`** gives Nammy its chest-mounted eyesight (`z = 1.312 m`): it spots seated and standing guests, dining tables, plated dishes, chairs, and wheeled luggage carts in real time, estimates how many meters away they are, draws crisp HUD brackets over the video feed inside RViz2, and alerts the lighting and service stack whenever a guest steps close (`< 1.15 m`).

---

## 1. Hotel Service Role & Hospitality Intelligence

- **Guest Proximity Awareness:** Detects standing guests (HOG pedestrian detector) and seated diners (HSV chromatic + aspect segmentation), computing approximate distance so Nammy pauses politely or flashes guest-interaction lighting before crowding anyone.
- **Luggage Cart & Obstacle Awareness:** Flags crimson/burgundy hotel luggage carts early (`175.0 / box_height`) visually alongside laser/sonar avoidance.
- **Real-Time Operator HUD (`RViz2 CameraPanel`):** Broadcasts `/camera/image_segmented` (with corner bracket overlays & labels) and JSON object summaries (`/vision/hotel_summary`) directly into the custom C++ `CameraPanel`.

---

## 2. Vision Processing Pipeline & Pinhole Distance Math (`sim_hotel_vision_node.py`)

### 2.1 CPU-Balanced Dual Detector Pipeline (`~13 Hz` Cap)
To prevent computer vision inference from slowing down Gazebo physics (`200 Hz`), `SimHotelVisionNode` processes frames at `min_interval = 0.075 s` (`~13 Hz` cap):
1. **Standing Guest Detector:** OpenCV Histogram of Oriented Gradients (`HOGDescriptor`) + linear SVM people detector.
2. **Calibrated Indoor HSV + Contour Masking:** Masks regions below the ceiling lights (`y ≥ 0.25 · H`) into semantic classes (emerald/royal blue guest attire, turquoise/oak dining tables & plates, crimson/burgundy luggage carts, dark seating furniture), cleans gaps with `5 × 5` morphological closing, and merges overlapping boxes via **Intersection-over-Union Non-Maximum Suppression** (`IoU` threshold `0.30 – 0.35`):

```text
IoU(A, B) = Area(A ∩ B) / Area(A ∪ B)     (suppress box if IoU > 0.35)
```

### 2.2 Pinhole Camera Distance Estimation
For a monocular perspective chest camera, real object height `H_real` relates to apparent image pixel height `h_px` through camera focal length `f_y` (calibrated into class constant `K_class = f_y · H_real`):

```text
Z ≈ K_class / h_px

  • Guest Proximity Estimate:  Z_guest  ≈ 210.0 / h_guest_px   [m]  (proximity alert when Z < 1.15 m)
  • Dining Table Estimate:     Z_dining ≈ 145.0 / h_dining_px  [m]
  • Luggage Cart Estimate:     Z_cart   ≈ 175.0 / h_cart_px    [m]
```

---

## 3. Real Robot vs. Simulation Equivalence

| Element | Real Physical Serving Robot | Simulation (`nammy_camera`) |
|---|---|---|
| **Optical Sensor** | Wide-angle chest USB/MIPI RGB color camera mounted on upper torso | Gazebo OGRE2 pinhole RGB camera plugin streaming `/camera/image_raw` & `/camera/camera_info` (`camera_optical_frame`) |
| **Perception Node** | Same OpenCV/ROS 2 HSV + HOG + NMS inference architecture | `sim_hotel_vision_node` (`sensor_msgs/Image`, `BEST_EFFORT`, `depth=1`) |
| **Outputs** | Visual segmentation overlay & structured telemetry JSON | `/camera/image_segmented` & `/vision/hotel_summary` |

---

## 4. Package Files & Interfaces (`src/nammy_camera`)

| Path | Role |
|---|---|
| `nammy_camera/sim_hotel_vision_node.py` | OpenCV HOG + HSV + IoU NMS vision node publishing annotated HUD video and JSON telemetry |
| `setup.py` / `package.xml` | Installs `sim_hotel_vision_node` console executable |

| Topic | Direction | Type | Description |
|---|---|---|---|
| `/camera/image_raw` | Subscribed | `sensor_msgs/Image` | Raw chest camera feed from Gazebo bridge (`BEST_EFFORT`) |
| `/hotel_service/status` | Subscribed | `std_msgs/String` | Displays live delivery stage inside HUD banner |
| `/camera/image_segmented` | Published | `sensor_msgs/Image` | Annotated RGB frame with color brackets & distance tags |
| `/vision/hotel_summary` | Published | `std_msgs/String` | JSON class counts, proximity summary & live FPS for `CameraPanel` |

```bash
# Run vision segmentation standalone alongside running Gazebo simulation
ros2 run nammy_camera sim_hotel_vision_node --ros-args -p use_sim_time:=true
```

---

<div align="center">

**Copyright © 2026 Naman Harshwal. All Rights Reserved.**  
*Software, Autonomy & Simulation Developer: **Naman Harshwal*** · *Hardware, Design Engineer & Owner of Roboroid: **Rajkumar Rao***

</div>

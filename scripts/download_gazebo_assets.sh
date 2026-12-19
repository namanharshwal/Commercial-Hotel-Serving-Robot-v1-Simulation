#!/usr/bin/env bash
# Commercial Hotel Serving Robot v1 — Autonomous Gazebo & ROS 2 Simulation
# Copyright (c) 2026 Naman Harshwal. All Rights Reserved.
# Lead Robotics, Software & Simulation Developer : Naman Harshwal <namanharshwal@gmail.com>
# Hardware, Mechanical Design & Roboroid Owner   : Rajkumar Rao
# License: Proprietary — All Rights Reserved (see LICENSE)
#
# Pre-downloads official Gazebo Fuel environment and furniture models referenced
# by worlds/grand_luxury_hotel.sdf into ~/.gz/fuel so Gazebo Harmonic launches smoothly.

set -euo pipefail

if ! command -v gz >/dev/null 2>&1; then
    echo "[ERROR] 'gz' CLI not found. Install ros-jazzy-ros-gz first."
    exit 1
fi

FUEL_URIS=(
    "https://fuel.gazebosim.org/1.0/Cole/models/Sunken Vase"
    "https://fuel.gazebosim.org/1.0/GoogleResearch/models/BAGEL_WITH_CHEESE"
    "https://fuel.gazebosim.org/1.0/GoogleResearch/models/Ecoforms_Plant_Container_FB6_Tur"
    "https://fuel.gazebosim.org/1.0/GoogleResearch/models/Ecoforms_Plant_Container_QP6CORAL"
    "https://fuel.gazebosim.org/1.0/GoogleResearch/models/Room_Essentials_Salad_Plate_Turquoise"
    "https://fuel.gazebosim.org/1.0/GoogleResearch/models/STEAK_SET"
    "https://fuel.gazebosim.org/1.0/GoogleResearch/models/Threshold_Porcelain_Spoon_Rest_White"
    "https://fuel.gazebosim.org/1.0/Mingfei/models/actor"
    "https://fuel.gazebosim.org/1.0/MovAi/models/Tugbot-charging-station"
    "https://fuel.gazebosim.org/1.0/OpenRobotics/models/Apartment"
    "https://fuel.gazebosim.org/1.0/OpenRobotics/models/Beer"
    "https://fuel.gazebosim.org/1.0/OpenRobotics/models/Bowl"
    "https://fuel.gazebosim.org/1.0/OpenRobotics/models/Cafe table"
    "https://fuel.gazebosim.org/1.0/OpenRobotics/models/Chair"
    "https://fuel.gazebosim.org/1.0/OpenRobotics/models/InformationCounter"
    "https://fuel.gazebosim.org/1.0/OpenRobotics/models/LampAndStand"
    "https://fuel.gazebosim.org/1.0/OpenRobotics/models/Law office"
    "https://fuel.gazebosim.org/1.0/OpenRobotics/models/MiniSofa"
    "https://fuel.gazebosim.org/1.0/OpenRobotics/models/OfficeChairBlack"
    "https://fuel.gazebosim.org/1.0/OpenRobotics/models/Plastic Cup"
    "https://fuel.gazebosim.org/1.0/OpenRobotics/models/Sofa"
    "https://fuel.gazebosim.org/1.0/OpenRobotics/models/Table Marble"
    "https://fuel.gazebosim.org/1.0/OpenRobotics/models/Table"
    "https://fuel.gazebosim.org/1.0/OpenRobotics/models/TrolleyBed"
    "https://fuel.gazebosim.org/1.0/OpenRobotics/models/VisitorChair"
)

echo "Downloading ${#FUEL_URIS[@]} Gazebo Fuel models into ${HOME}/.gz/fuel ..."
FAILED=0
for uri in "${FUEL_URIS[@]}"; do
    echo " -> Fetching: ${uri}"
    if ! gz fuel download -v 3 -u "${uri}"; then
        echo "[WARN] Retry failed or skipped for: ${uri}"
        FAILED=$((FAILED + 1))
    fi
done

echo "Fuel download complete (failures=${FAILED})."

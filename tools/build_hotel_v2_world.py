#!/usr/bin/env python3
# Commercial Hotel Serving Robot v2 — Autonomous 5-Floor Gazebo & ROS 2 Simulation
# Copyright (c) 2026 Naman Harshwal. All Rights Reserved.
# Lead Robotics, Software & Simulation Developer : Naman Harshwal <namanharshwal@gmail.com>
# Hardware, Mechanical Design & Roboroid Owner   : Rajkumar Rao
# License: Proprietary — All Rights Reserved (see LICENSE)
"""
Generate The Grand Celeste Hotel v2 Multi-Floor World SDF and matching
floor/destination metadata from the pristine v1 `grand_luxury_hotel.sdf`.

V1 remains 100% untouched. All v2 slabs contain the clean 2.70m x 2.70m
panoramic elevator shaft cutout at world (0.0, -13.5), Floor 1 features
an enclosed front entrance glass wall and 1.70m suite/bistro doorways,
and Floors 3, 4, and 5 are fully built and furnished for multipurpose
multi-floor autonomous hotel service.
"""

import copy
import json
import math
import os
import xml.etree.ElementTree as ET


REPO_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
V1_SDF_PATH = os.path.join(
    REPO_ROOT, "src", "nammy_gazebo", "worlds", "grand_luxury_hotel.sdf"
)
V2_SDF_PATH = os.path.join(
    REPO_ROOT, "src", "nammy_gazebo", "worlds", "grand_luxury_hotel_v2.sdf"
)
V2_MAPS_DIR = os.path.join(REPO_ROOT, "maps", "v2")
V2_DEST_JSON = os.path.join(V2_MAPS_DIR, "multifloor_destinations_v2.json")

BUILDING_OFFSET_X = 3.0
BUILDING_OFFSET_Y = 0.0

# Panoramic elevator placed at world (0.0, -13.5, 0.0)
# Cab floor outer North edge is world Y = -12.195; landing slabs end at -12.185 (1.0cm gap)
SHAFT_WORLD_X0 = -1.35
SHAFT_WORLD_X1 = 1.35
SHAFT_WORLD_Y0 = -14.85
SHAFT_WORLD_Y1 = -12.185

# Building-local coordinates for the shaft hole
SHAFT_LOC_X0 = SHAFT_WORLD_X0 - BUILDING_OFFSET_X  # -4.35
SHAFT_LOC_X1 = SHAFT_WORLD_X1 - BUILDING_OFFSET_X  # -1.65
SHAFT_LOC_Y0 = SHAFT_WORLD_Y0 - BUILDING_OFFSET_Y  # -14.85
SHAFT_LOC_Y1 = SHAFT_WORLD_Y1 - BUILDING_OFFSET_Y  # -12.185

FUEL_OR = "https://fuel.gazebosim.org/1.0/OpenRobotics/models/"
FUEL_GR = "https://fuel.gazebosim.org/1.0/GoogleResearch/models/"
FUEL_COLE = "https://fuel.gazebosim.org/1.0/Cole/models/"
ACTOR_MESH_DIR = "https://fuel.gazebosim.org/1.0/Mingfei/models/actor/tip/files/meshes/"

FLOOR_Z = {
    1: 0.120,
    2: 3.645,
    3: 7.125,
    4: 10.625,
    5: 14.125,
}


def world_to_map(wx: float, wy: float, wyaw: float = 0.0):
    """Unified F1-F5 ROS map transform matching v1 convention."""
    mx = 8.0 - wy
    my = wx
    myaw = math.atan2(math.sin(wyaw + math.pi / 2.0), math.cos(wyaw + math.pi / 2.0))
    return round(mx, 4), round(my, 4), round(myaw, 4)


def make_material_el(ambient, diffuse, specular="0.15 0.15 0.15 1", emissive=None, pbr=None):
    mat = ET.Element("material")
    ET.SubElement(mat, "ambient").text = ambient
    ET.SubElement(mat, "diffuse").text = diffuse
    if specular:
        ET.SubElement(mat, "specular").text = specular
    if emissive:
        ET.SubElement(mat, "emissive").text = emissive
    if pbr:
        pbr_el = ET.SubElement(mat, "pbr")
        m_el = ET.SubElement(pbr_el, "metal")
        for k, v in pbr.items():
            ET.SubElement(m_el, k).text = str(v)
    return mat


def make_box_link(
    name: str,
    pose: str,
    size: str,
    mat_template: ET.Element,
    collision: bool = True,
    cast_shadows: bool = True,
) -> ET.Element:
    link = ET.Element("link", {"name": name})
    ET.SubElement(link, "pose").text = pose
    if collision:
        col = ET.SubElement(link, "collision", {"name": "col"})
        geom = ET.SubElement(col, "geometry")
        box = ET.SubElement(geom, "box")
        ET.SubElement(box, "size").text = size
        surf = ET.SubElement(col, "surface")
        fr = ET.SubElement(surf, "friction")
        ET.SubElement(fr, "ode")
        ET.SubElement(surf, "bounce")
        ET.SubElement(surf, "contact")
    vis = ET.SubElement(link, "visual", {"name": "vis"})
    if not cast_shadows:
        ET.SubElement(vis, "cast_shadows").text = "false"
    vgeom = ET.SubElement(vis, "geometry")
    vbox = ET.SubElement(vgeom, "box")
    ET.SubElement(vbox, "size").text = size
    vis.append(copy.deepcopy(mat_template))
    inert = ET.SubElement(link, "inertial")
    ET.SubElement(inert, "pose").text = "0 0 0 0 0 0"
    ET.SubElement(inert, "mass").text = "1"
    iner = ET.SubElement(inert, "inertia")
    for k in ("ixx", "ixy", "ixz", "iyy", "iyz", "izz"):
        ET.SubElement(iner, k).text = "1" if k in ("ixx", "iyy", "izz") else "0"
    ET.SubElement(link, "enable_wind").text = "false"
    return link


def split_slab_link(
    slab_link: ET.Element,
    prefix: str,
    x0: float,
    x1: float,
    y0: float,
    y1: float,
    hx0: float,
    hx1: float,
    hy0: float,
    hy1: float,
    z_center: float,
    thickness: float,
    collision: bool = True,
):
    """Split a rectangular horizontal slab around the shaft hole [hx0,hx1] x [hy0,hy1]."""
    mat = slab_link.find("./visual/material")
    if mat is None:
        mat = make_material_el("0.82 0.78 0.72 1", "0.85 0.82 0.76 1")
    rects = [
        ("west", x0, hx0, y0, y1),
        ("east", hx1, x1, y0, y1),
        ("north", hx0, hx1, hy1, y1),
        ("south", hx0, hx1, y0, hy0),
    ]
    out_links = []
    for tag, ax0, ax1, ay0, ay1 in rects:
        sx = ax1 - ax0
        sy = ay1 - ay0
        if sx <= 0.01 or sy <= 0.01:
            continue
        cx = 0.5 * (ax0 + ax1)
        cy = 0.5 * (ay0 + ay1)
        out_links.append(
            make_box_link(
                f"{prefix}_{tag}",
                f"{cx:.4f} {cy:.4f} {z_center:.4f} 0 0 0",
                f"{sx:.4f} {sy:.4f} {thickness:.4f}",
                mat,
                collision=collision,
            )
        )
    return out_links


def make_include(name: str, uri: str, pose: str) -> ET.Element:
    inc = ET.Element("include")
    ET.SubElement(inc, "uri").text = uri
    ET.SubElement(inc, "name").text = name
    ET.SubElement(inc, "pose").text = pose
    return inc


def make_point_light(name: str, pose: str, diffuse="0.98 0.92 0.82 1", range_m="16") -> ET.Element:
    light = ET.Element("light", {"name": name, "type": "point"})
    ET.SubElement(light, "pose").text = pose
    ET.SubElement(light, "diffuse").text = diffuse
    ET.SubElement(light, "specular").text = "0.25 0.25 0.25 1"
    att = ET.SubElement(light, "attenuation")
    ET.SubElement(att, "range").text = range_m
    ET.SubElement(att, "linear").text = "0.18"
    ET.SubElement(att, "constant").text = "0.35"
    ET.SubElement(att, "quadratic").text = "0.012"
    ET.SubElement(light, "cast_shadows").text = "false"
    return light


def make_actor(name: str, anim: str, pose: str) -> ET.Element:
    """Create static-pose animated hotel guest/staff actor."""
    mesh = f"{ACTOR_MESH_DIR}{anim}.dae"
    act = ET.Element("actor", {"name": name})
    skin = ET.SubElement(act, "skin")
    ET.SubElement(skin, "filename").text = mesh
    ET.SubElement(skin, "scale").text = "1.0"
    an = ET.SubElement(act, "animation", {"name": anim})
    ET.SubElement(an, "filename").text = mesh
    ET.SubElement(an, "interpolate_x").text = "true"
    sc = ET.SubElement(act, "script")
    ET.SubElement(sc, "loop").text = "true"
    ET.SubElement(sc, "auto_start").text = "true"
    traj = ET.SubElement(sc, "trajectory", {"id": "0", "type": anim})
    for t in ("0", "60"):
        wp = ET.SubElement(traj, "waypoint")
        ET.SubElement(wp, "time").text = t
        ET.SubElement(wp, "pose").text = pose
    return act


def make_static_box_model(
    name: str,
    pose: str,
    size: str,
    mat: ET.Element,
    collision: bool = True,
) -> ET.Element:
    m = ET.Element("model", {"name": name})
    ET.SubElement(m, "static").text = "true"
    ET.SubElement(m, "pose").text = pose
    m.append(make_box_link("body", "0 0 0 0 0 0", size, mat, collision=collision))
    return m


def make_open_door_assembly(
    name: str,
    center_wx: float,
    center_wy: float,
    z_floor: float,
    axis: str,
    swing_sign: float,
    width: float = 1.70,
    wall_thick: float = 0.20,
) -> ET.Element:
    """
    Create a crisp walnut door frame + transom + 90-degree open leaf so the
    clear width >= 1.54m is physically unobstructed for Nav2 navigation.
    axis='x' means wall runs along X (door opening along X, swing into +/-Y).
    """
    m = ET.Element("model", {"name": name})
    ET.SubElement(m, "static").text = "true"
    yaw = 0.0 if axis == "x" else math.pi / 2.0
    ET.SubElement(m, "pose").text = f"{center_wx:.3f} {center_wy:.3f} {z_floor:.3f} 0 0 {yaw:.4f}"

    walnut = make_material_el("0.22 0.13 0.08 1", "0.35 0.21 0.13 1", "0.2 0.2 0.2 1")
    leaf_oak = make_material_el("0.42 0.28 0.16 1", "0.56 0.38 0.22 1", "0.15 0.15 0.15 1")
    brass = make_material_el("0.75 0.60 0.25 1", "0.88 0.72 0.32 1", "0.6 0.5 0.3 1")

    half = width / 2.0
    # Transom header between y_top=2.28 and ceiling 3.30 -> h=1.02, z_c=2.79
    m.append(
        make_box_link(
            "transom",
            f"0 0 2.79 0 0 0",
            f"{width:.3f} {wall_thick:.3f} 1.02",
            make_material_el("0.88 0.85 0.80 1", "0.93 0.90 0.86 1", "0.05 0.05 0.05 1"),
            collision=True,
        )
    )
    # Jambs & header trim (visual + slight 4cm collision)
    for side, sx in (("jamb_l", -half + 0.03), ("jamb_r", half - 0.03)):
        m.append(
            make_box_link(
                side,
                f"{sx:.3f} 0 1.14 0 0 0",
                f"0.06 {wall_thick + 0.04:.3f} 2.28",
                walnut,
                collision=True,
            )
        )
    m.append(
        make_box_link(
            "header_trim",
            "0 0 2.25 0 0 0",
            f"{width:.3f} {wall_thick + 0.04:.3f} 0.08",
            walnut,
            collision=False,
        )
    )
    # 90-degree open door leaf tucked neatly on left jamb side along +/-Y
    leaf_len = 0.92
    ly = swing_sign * (wall_thick * 0.5 + leaf_len * 0.5)
    lx = -half + 0.09
    m.append(
        make_box_link(
            "open_leaf",
            f"{lx:.3f} {ly:.3f} 1.10 0 0 0",
            f"0.05 {leaf_len:.3f} 2.20",
            leaf_oak,
            collision=True,
        )
    )
    m.append(
        make_box_link(
            "door_handle",
            f"{lx + 0.035:.3f} {ly + swing_sign * 0.34:.3f} 1.02 0 0 0",
            "0.03 0.14 0.04",
            brass,
            collision=False,
        )
    )
    return m


def make_king_bed(name: str, pose: str, runner_rgb="0.58 0.14 0.18 1") -> ET.Element:
    """Luxury 2.0m x 2.2m hotel king bed resting cleanly at local z=0."""
    m = ET.Element("model", {"name": name})
    ET.SubElement(m, "static").text = "true"
    ET.SubElement(m, "pose").text = pose

    walnut = make_material_el("0.20 0.12 0.07 1", "0.30 0.18 0.11 1", "0.15 0.15 0.15 1")
    linen = make_material_el("0.88 0.87 0.84 1", "0.96 0.95 0.92 1", "0.08 0.08 0.08 1")
    runner = make_material_el(runner_rgb, runner_rgb, "0.1 0.1 0.1 1")
    gold_lamp = make_material_el("0.85 0.72 0.32 1", "0.95 0.82 0.38 1", "0.4 0.4 0.4 1", emissive="0.25 0.18 0.06 1")

    m.append(make_box_link("base", "0 0 0.16 0 0 0", "2.10 1.90 0.32", walnut, collision=True))
    m.append(make_box_link("mattress", "0.04 0 0.43 0 0 0", "2.00 1.82 0.24", linen, collision=True))
    m.append(make_box_link("headboard", "-1.01 0 0.62 0 0 0", "0.12 2.08 1.24", walnut, collision=True))
    m.append(make_box_link("runner", "0.55 0 0.555 0 0 0", "0.62 1.84 0.02", runner, collision=False))
    m.append(make_box_link("pillow_l", "-0.70 0.46 0.60 0 0 0", "0.42 0.68 0.14", linen, collision=False))
    m.append(make_box_link("pillow_r", "-0.70 -0.46 0.60 0 0 0", "0.42 0.68 0.14", linen, collision=False))
    # Nightstands & warm bedside lamps
    for s, sy in (("ns_l", 1.24), ("ns_r", -1.24)):
        m.append(make_box_link(s, f"-0.78 {sy:.2f} 0.26 0 0 0", "0.46 0.46 0.52", walnut, collision=True))
        m.append(make_box_link(f"{s}_lamp", f"-0.78 {sy:.2f} 0.66 0 0 0", "0.18 0.18 0.26", gold_lamp, collision=False))
    return m


def make_wardrobe(name: str, pose: str) -> ET.Element:
    walnut = make_material_el("0.22 0.14 0.08 1", "0.33 0.21 0.12 1", "0.2 0.2 0.2 1")
    return make_static_box_model(name, pose, "0.60 1.60 2.15", walnut, collision=True)


def make_glass_balustrade(name: str, pose: str, length_x: float, length_y: float) -> ET.Element:
    """Atrium void safety barrier: marble curb + tempered glass + steel handrail."""
    m = ET.Element("model", {"name": name})
    ET.SubElement(m, "static").text = "true"
    ET.SubElement(m, "pose").text = pose

    curb = make_material_el("0.55 0.52 0.48 1", "0.68 0.65 0.60 1", "0.2 0.2 0.2 1")
    glass = make_material_el("0.50 0.78 0.90 0.32", "0.60 0.85 0.95 0.32", "0.9 0.9 0.9 1")
    steel = make_material_el("0.68 0.72 0.76 1", "0.80 0.84 0.88 1", "0.8 0.8 0.8 1", pbr={"metalness": 0.9, "roughness": 0.2})

    m.append(make_box_link("curb", "0 0 0.15 0 0 0", f"{length_x:.3f} {length_y:.3f} 0.30", curb, collision=True))
    m.append(
        make_box_link(
            "glass",
            "0 0 0.70 0 0 0",
            f"{min(length_x, 0.05) if length_x < length_y else length_x:.3f} "
            f"{min(length_y, 0.05) if length_y < length_x else length_y:.3f} 0.80",
            glass,
            collision=True,
            cast_shadows=False,
        )
    )
    m.append(make_box_link("rail", "0 0 1.125 0 0 0", f"{length_x:.3f} {length_y:.3f} 0.05", steel, collision=True))
    return m


def add_corridor_wall(building: ET.Element, name: str, wx0: float, wx1: float, wy0: float, wy1: float, z0: float, height: float, mat: ET.Element):
    cx_w = 0.5 * (wx0 + wx1)
    cy_w = 0.5 * (wy0 + wy1)
    sx = abs(wx1 - wx0)
    sy = abs(wy1 - wy0)
    if sx < 0.02 or sy < 0.02:
        return
    cx_loc = cx_w - BUILDING_OFFSET_X
    cy_loc = cy_w - BUILDING_OFFSET_Y
    cz_loc = z0 + height * 0.5
    building.append(
        make_box_link(
            name,
            f"{cx_loc:.4f} {cy_loc:.4f} {cz_loc:.4f} 0 0 0",
            f"{sx:.4f} {sy:.4f} {height:.4f}",
            mat,
            collision=True,
        )
    )


def build_world():
    tree = ET.parse(V1_SDF_PATH)
    root = tree.getroot()
    world = root.find("world")
    world.attrib["name"] = "grand_luxury_hotel_v2_world"

    building = [m for m in world.findall("model") if m.attrib.get("name") == "grand_celeste_hotel_building"][0]

    # ------------------------------------------------------------------
    # 1. Cut elevator shaft pit out of EVERY walkable floor slab (F1..F5)
    # ------------------------------------------------------------------
    slab_specs = {
        "ground_floor_slab": (-13.0, 13.0, -17.0, 17.0, 0.06, 0.12, True),
        "floor_2_slab": (-13.0, 13.0, -17.0, 17.0, 3.50, 0.25, True),
        "floor_2_restaurant_parquet": (-12.75, 12.75, -16.75, 16.75, 3.635, 0.02, True),
        "floor_3_slab_south": (-13.0, 13.0, -17.0, -8.0, 7.00, 0.25, True),
        "floor_4_slab": (-13.0, 13.0, -17.0, 17.0, 10.50, 0.25, True),
        "floor_5_slab": (-13.0, 13.0, -17.0, 17.0, 14.00, 0.25, True),
    }
    for link in list(building.findall("link")):
        lname = link.attrib.get("name", "")
        if lname in slab_specs:
            x0, x1, y0, y1, zc, th, col = slab_specs[lname]
            new_links = split_slab_link(
                link,
                lname,
                x0,
                x1,
                y0,
                y1,
                SHAFT_LOC_X0,
                SHAFT_LOC_X1,
                SHAFT_LOC_Y0,
                SHAFT_LOC_Y1,
                zc,
                th,
                collision=col,
            )
            building.remove(link)
            for nl in new_links:
                building.append(nl)

    # Remove old narrow static suite_101_door / suite_102_door and solid F1 corridor walls
    for m in list(world.findall("model")):
        if m.attrib.get("name") in ("suite_101_door", "suite_102_door"):
            world.remove(m)
    wall_mat = make_material_el("0.88 0.85 0.80 1", "0.93 0.90 0.85 1", "0.08 0.08 0.08 1")
    for link in list(building.findall("link")):
        ln = link.attrib.get("name", "")
        if ln in ("corridor_wall_north", "corridor_wall_south", "corridor_carpet"):
            if ln == "corridor_wall_north":
                m_found = link.find("./visual/material")
                if m_found is not None:
                    wall_mat = copy.deepcopy(m_found)
            building.remove(link)

    # ------------------------------------------------------------------
    # 2. FLOOR 1 UPGRADES: Enclosed front glass + 1.70m Suite/Bistro doors
    # ------------------------------------------------------------------
    f1_front_glass_mat = make_material_el(
        "0.55 0.80 0.90 0.28",
        "0.65 0.88 0.96 0.28",
        "0.95 0.95 0.98 1",
    )
    building.append(
        make_box_link(
            "floor_1_front_glass",
            "-13.0 0.0 1.75 0 0 0",
            "0.12 6.0 3.50",
            f1_front_glass_mat,
            collision=True,
            cast_shadows=False,
        )
    )
    # Visible F1 corridor carpet strip (slightly above ground_floor_slab top 0.120)
    f1_carpet_mat = make_material_el("0.52 0.12 0.16 1", "0.64 0.16 0.20 1", "0.05 0.05 0.05 1")
    building.append(
        make_box_link(
            "corridor_carpet",
            "6.5 0 0.122 0 0 0",
            "13.0 2.8 0.004",
            f1_carpet_mat,
            collision=False,
            cast_shadows=False,
        )
    )
    # Split F1 North & South Suite walls around wide 1.70m doorways at world X in [7.15, 8.85]
    add_corridor_wall(building, "f1_corridor_n_w", 3.00, 7.15, 1.70, 1.90, 0.12, 3.38, wall_mat)
    add_corridor_wall(building, "f1_corridor_n_e", 8.85, 15.83, 1.70, 1.90, 0.12, 3.38, wall_mat)
    add_corridor_wall(building, "f1_corridor_s_w", 3.00, 7.15, -1.90, -1.70, 0.12, 3.38, wall_mat)
    add_corridor_wall(building, "f1_corridor_s_e", 8.85, 15.83, -1.90, -1.70, 0.12, 3.38, wall_mat)

    world.append(make_open_door_assembly("suite_101_open_door", 8.00, 1.80, FLOOR_Z[1], "x", +1.0))
    world.append(make_open_door_assembly("suite_102_open_door", 8.00, -1.80, FLOOR_Z[1], "x", -1.0))

    # Move suite_101_armchair to East side of suite_101_table so West approach at (11.4, 3.5) is wide open
    for inc in world.findall("include"):
        if inc.findtext("name", "").strip() == "suite_101_armchair":
            inc.find("pose").text = "13.8 3.5 0.12 0 0 3.14159"

    # ------------------------------------------------------------------
    # 3. INCLUDE THE PANORAMIC ELEVATOR
    # ------------------------------------------------------------------
    world.append(
        make_include("hotel_panoramic_elevator", "model://hotel_panoramic_elevator", "0.0 -13.5 0.0 0 0 0")
    )

    # Subtle golden elevator lobby welcome carpets on Floors 1..5 at Y = -10.8
    lobby_mat = make_material_el("0.45 0.34 0.12 1", "0.62 0.48 0.18 1", "0.1 0.1 0.1 1")
    for fk, zf in FLOOR_Z.items():
        building.append(
            make_box_link(
                f"f{fk}_elevator_lobby_mat",
                f"{0.0 - BUILDING_OFFSET_X:.2f} -11.0 {zf + 0.002:.4f} 0 0 0",
                "2.6 1.8 0.004",
                lobby_mat,
                collision=False,
                cast_shadows=False,
            )
        )

    # ------------------------------------------------------------------
    # 4. FLOOR 3: GRAND ATRIUM, CONFERENCE HALL A, STUDY LOUNGE & BANQUET
    # ------------------------------------------------------------------
    z3 = FLOOR_Z[3]  # 7.125
    # Atrium perimeter tempered glass balustrades with collisions enclosing void [-3,+9]x[-8,+8]
    world.append(make_glass_balustrade("f3_atrium_rail_w", f"-3.05 0.0 {z3:.3f} 0 0 0", 0.10, 16.20))
    world.append(make_glass_balustrade("f3_atrium_rail_e", f"9.05 0.0 {z3:.3f} 0 0 0", 0.10, 16.20))
    world.append(make_glass_balustrade("f3_atrium_rail_n", f"3.00 8.05 {z3:.3f} 0 0 0", 12.20, 0.10))
    world.append(make_glass_balustrade("f3_atrium_rail_s", f"3.00 -8.05 {z3:.3f} 0 0 0", 12.20, 0.10))

    # North Wing: Executive Conference Hall A (robot serves at (3.0, 11.2, +pi/2))
    world.append(make_include("f3_conf_table_w", f"{FUEL_OR}Table", f"2.25 13.0 {z3:.3f} 0 0 0"))
    world.append(make_include("f3_conf_table_e", f"{FUEL_OR}Table", f"3.75 13.0 {z3:.3f} 0 0 0"))
    for idx, cx in enumerate((1.9, 2.65, 3.35, 4.1)):
        world.append(make_include(f"f3_conf_chair_n{idx+1}", f"{FUEL_OR}OfficeChairBlack", f"{cx:.2f} 13.9 {z3:.3f} 0 0 -1.5708"))
    world.append(make_include("f3_conf_chair_w", f"{FUEL_OR}OfficeChairBlack", f"1.15 13.0 {z3:.3f} 0 0 0"))
    world.append(make_include("f3_conf_chair_e", f"{FUEL_OR}OfficeChairBlack", f"4.85 13.0 {z3:.3f} 0 0 3.14159"))
    # Boardroom center coffee & refreshment plates (Table top z = z3 + 1.015 = 8.140)
    world.append(make_include("f3_conf_plate_1", f"{FUEL_GR}Room_Essentials_Salad_Plate_Turquoise", f"2.25 13.20 {z3 + 1.015:.3f} 0 0 0"))
    world.append(make_include("f3_conf_cup_1", f"{FUEL_OR}Plastic Cup", f"3.75 13.20 {z3 + 1.015:.3f} 0 0 0"))
    world.append(make_include("f3_conf_vase", f"{FUEL_COLE}Sunken Vase", f"3.00 13.00 {z3 + 1.015:.3f} 0 0 0"))
    world.append(make_actor("f3_conf_exec_1", "sitting", f"2.65 13.85 {z3 + 0.58:.3f} 0 0 -1.5708"))
    world.append(make_actor("f3_conf_exec_2", "sitting", f"4.80 13.00 {z3 + 0.58:.3f} 0 0 3.14159"))

    # NW Podium & VIP Refreshment Station (f3_podium_coffee at (-4.5, 12.2, +pi/2))
    world.append(make_include("f3_podium_counter", f"{FUEL_OR}InformationCounter", f"-4.5 14.5 {z3:.3f} 0 0 1.5708"))
    world.append(make_include("f3_podium_snack", f"{FUEL_GR}BAGEL_WITH_CHEESE", f"-4.2 14.5 {z3 + 1.105:.3f} 0 0 0"))
    world.append(make_actor("f3_conf_presenter", "stand", f"-4.5 15.6 {z3 + 0.96:.3f} 0 0 -1.5708"))
    world.append(make_include("f3_exec_sofa_table", f"{FUEL_OR}Table Marble", f"-7.2 11.5 {z3:.3f} 0 0 0"))
    world.append(make_include("f3_exec_sofa_w", f"{FUEL_OR}Sofa", f"-8.8 11.5 {z3:.3f} 0 0 0"))

    # West Promenade: Study & Coffee Lounge (f3_study_west at (-5.3, 2.0, pi))
    world.append(make_include("f3_study_table_1", f"{FUEL_OR}Cafe table", f"-7.0 2.0 {z3:.3f} 0 0 0"))
    world.append(make_include("f3_study_chair_1n", f"{FUEL_OR}VisitorChair", f"-7.0 2.85 {z3:.3f} 0 0 -1.5708"))
    world.append(make_include("f3_study_chair_1s", f"{FUEL_OR}VisitorChair", f"-7.0 1.15 {z3:.3f} 0 0 1.5708"))
    world.append(make_actor("f3_study_guest", "sitting", f"-7.0 2.80 {z3 + 0.58:.3f} 0 0 -1.5708"))

    world.append(make_include("f3_study_table_2", f"{FUEL_OR}Cafe table", f"-7.0 -4.0 {z3:.3f} 0 0 0"))
    world.append(make_include("f3_study_chair_2n", f"{FUEL_OR}Chair", f"-7.0 -3.25 {z3:.3f} 0 0 -1.5708"))
    world.append(make_include("f3_study_chair_2s", f"{FUEL_OR}Chair", f"-7.0 -4.75 {z3:.3f} 0 0 1.5708"))

    # East Promenade: Banquet Espresso & Catering Counter (f3_banquet_east at (12.2, 0.0, 0.0))
    world.append(make_include("f3_banquet_counter", "model://kitchen_prep_counter", f"14.4 0.0 {z3:.3f} 0 0 3.14159"))
    world.append(make_actor("f3_banquet_chef", "stand", f"15.1 0.0 {z3 + 0.96:.3f} 0 0 3.14159"))
    world.append(make_include("f3_banquet_table_n", f"{FUEL_OR}Cafe table", f"12.0 4.5 {z3:.3f} 0 0 0"))
    world.append(make_include("f3_banquet_table_s", f"{FUEL_OR}Cafe table", f"12.0 -4.5 {z3:.3f} 0 0 0"))
    world.append(make_include("f3_foyer_planter_w", f"{FUEL_GR}Ecoforms_Plant_Container_FB6_Tur", f"-7.8 -12.5 {z3:.3f} 0 0 0"))
    world.append(make_include("f3_foyer_planter_e", f"{FUEL_GR}Ecoforms_Plant_Container_QP6CORAL", f"7.8 -12.5 {z3:.3f} 0 0 0"))
    for lx, ly, name in ((0.0, 12.0, "f3_light_n"), (3.0, -4.0, "f3_light_s")):
        world.append(make_point_light(name, f"{lx} {ly} {z3 + 3.0:.2f} 0 0 0", range_m="24"))

    # ------------------------------------------------------------------
    # 5. FLOOR 4: GUEST SUITES 401-404 (ROOM SERVICE) & PANTRY ALCOVE
    # ------------------------------------------------------------------
    z4 = FLOOR_Z[4]  # 10.625
    # Suite & Spine Walls (height 3.375m up to underside of floor_5_slab)
    add_corridor_wall(building, "f4_corr_n_1", -9.825, -6.20, 1.60, 1.80, z4, 3.375, wall_mat)
    add_corridor_wall(building, "f4_corr_n_2", -4.50, -1.70, 1.60, 1.80, z4, 3.375, wall_mat)
    add_corridor_wall(building, "f4_corr_n_3", 1.70, 5.20, 1.60, 1.80, z4, 3.375, wall_mat)
    add_corridor_wall(building, "f4_corr_n_4", 6.90, 15.825, 1.60, 1.80, z4, 3.375, wall_mat)

    add_corridor_wall(building, "f4_corr_s_1", -9.825, -6.20, -1.80, -1.60, z4, 3.375, wall_mat)
    add_corridor_wall(building, "f4_corr_s_2", -4.50, -1.70, -1.80, -1.60, z4, 3.375, wall_mat)
    add_corridor_wall(building, "f4_corr_s_3", 1.70, 5.20, -1.80, -1.60, z4, 3.375, wall_mat)
    add_corridor_wall(building, "f4_corr_s_4", 6.90, 15.825, -1.80, -1.60, z4, 3.375, wall_mat)

    # Central N-S Spine walls creating Suite 401/402/403/404 privacy & Floor 4 Pantry Alcove
    add_corridor_wall(building, "f4_spine_w_n", -1.80, -1.60, 1.70, 16.825, z4, 3.375, wall_mat)
    add_corridor_wall(building, "f4_spine_e_n", 1.60, 1.80, 1.70, 16.825, z4, 3.375, wall_mat)
    add_corridor_wall(building, "f4_spine_w_s", -1.80, -1.60, -10.50, -1.70, z4, 3.375, wall_mat)
    add_corridor_wall(building, "f4_spine_e_s", 1.60, 1.80, -10.50, -1.70, z4, 3.375, wall_mat)
    add_corridor_wall(building, "f4_suite_403_south", -9.825, -1.60, -10.60, -10.40, z4, 3.375, wall_mat)
    add_corridor_wall(building, "f4_suite_404_south", 1.60, 15.825, -10.60, -10.40, z4, 3.375, wall_mat)

    # Floor 4 crimson-gold hallway carpets
    building.append(make_box_link("f4_carpet_ew", f"{3.0 - BUILDING_OFFSET_X:.2f} 0.0 {z4 + 0.002:.4f} 0 0 0", "25.4 2.8 0.004", f1_carpet_mat, collision=False, cast_shadows=False))
    building.append(make_box_link("f4_carpet_ns", f"{0.0 - BUILDING_OFFSET_X:.2f} 2.0 {z4 + 0.002:.4f} 0 0 0", "2.8 25.0 0.004", f1_carpet_mat, collision=False, cast_shadows=False))

    # Open 1.70m Suite Doors
    world.append(make_open_door_assembly("f4_door_401", -5.35, 1.70, z4, "x", +1.0))
    world.append(make_open_door_assembly("f4_door_402", 6.05, 1.70, z4, "x", +1.0))
    world.append(make_open_door_assembly("f4_door_403", -5.35, -1.70, z4, "x", -1.0))
    world.append(make_open_door_assembly("f4_door_404", 6.05, -1.70, z4, "x", -1.0))

    # Floor 4 Housekeeping & Room-Service Staging Pantry (North Spine, f4_pantry at (0.0, 13.6, +pi/2))
    world.append(make_include("f4_pantry_counter", "model://kitchen_prep_counter", f"0.0 15.6 {z4:.3f} 0 0 -1.5708"))
    world.append(make_include("f4_pantry_linen_cart", f"{FUEL_OR}TrolleyBed", f"-1.1 14.2 {z4:.3f} 0 0 1.5708"))
    world.append(make_actor("f4_pantry_attendant", "stand", f"0.8 14.9 {z4 + 0.96:.3f} 0 0 -1.5708"))

    # Suite 401 (NW) — Room-service table at (-5.35, 6.0); stop at (-5.35, 4.55)
    world.append(make_king_bed("f4_s401_bed", f"-7.5 13.0 {z4:.3f} 0 0 0", "0.52 0.14 0.18 1"))
    world.append(make_wardrobe("f4_s401_wardrobe", f"-9.3 8.0 {z4 + 1.075:.3f} 0 0 0"))
    world.append(make_include("f4_s401_table", f"{FUEL_OR}Cafe table", f"-5.35 6.0 {z4:.3f} 0 0 0"))
    world.append(make_include("f4_s401_chair_w", f"{FUEL_OR}Chair", f"-6.15 6.0 {z4:.3f} 0 0 0"))
    world.append(make_include("f4_s401_chair_e", f"{FUEL_OR}Chair", f"-4.55 6.0 {z4:.3f} 0 0 3.14159"))
    world.append(make_actor("f4_s401_guest", "sitting", f"-4.60 6.0 {z4 + 0.58:.3f} 0 0 3.14159"))
    # Pre-existing empty plate for realistic bussing from Suite 401
    world.append(make_include("f4_s401_used_plate", f"{FUEL_GR}Room_Essentials_Salad_Plate_Turquoise", f"-5.55 6.0 {z4 + 0.775:.3f} 0 0 0"))

    # Suite 402 (NE Royal Suite) — Room-service table at (6.05, 6.0); stop at (6.05, 4.55)
    world.append(make_king_bed("f4_s402_bed", f"12.5 13.0 {z4:.3f} 0 0 3.14159", "0.14 0.30 0.52 1"))
    world.append(make_include("f4_s402_sofa", f"{FUEL_OR}Sofa", f"12.8 6.5 {z4:.3f} 0 0 3.14159"))
    world.append(make_include("f4_s402_coffee_table", f"{FUEL_OR}Table Marble", f"10.8 6.5 {z4:.3f} 0 0 0"))
    world.append(make_include("f4_s402_table", f"{FUEL_OR}Cafe table", f"6.05 6.0 {z4:.3f} 0 0 0"))
    world.append(make_include("f4_s402_chair_w", f"{FUEL_OR}Chair", f"5.25 6.0 {z4:.3f} 0 0 0"))
    world.append(make_include("f4_s402_chair_e", f"{FUEL_OR}Chair", f"6.85 6.0 {z4:.3f} 0 0 3.14159"))
    world.append(make_actor("f4_s402_guest", "sitting", f"6.80 6.0 {z4 + 0.58:.3f} 0 0 3.14159"))

    # Suite 403 (SW) — Room-service table at (-5.35, -5.4); stop at (-5.35, -3.95)
    world.append(make_king_bed("f4_s403_bed", f"-7.5 -8.5 {z4:.3f} 0 0 0", "0.18 0.44 0.32 1"))
    world.append(make_include("f4_s403_table", f"{FUEL_OR}Cafe table", f"-5.35 -5.4 {z4:.3f} 0 0 0"))
    world.append(make_include("f4_s403_chair_w", f"{FUEL_OR}VisitorChair", f"-6.20 -5.4 {z4:.3f} 0 0 0"))
    world.append(make_include("f4_s403_chair_e", f"{FUEL_OR}VisitorChair", f"-4.50 -5.4 {z4:.3f} 0 0 3.14159"))
    world.append(make_actor("f4_s403_guest", "sitting", f"-4.55 -5.4 {z4 + 0.58:.3f} 0 0 3.14159"))

    # Suite 404 (SE) — Room-service table at (6.05, -5.4); stop at (6.05, -3.95)
    world.append(make_king_bed("f4_s404_bed", f"12.5 -8.2 {z4:.3f} 0 0 3.14159", "0.52 0.38 0.14 1"))
    world.append(make_include("f4_s404_table", f"{FUEL_OR}Cafe table", f"6.05 -5.4 {z4:.3f} 0 0 0"))
    world.append(make_include("f4_s404_chair_w", f"{FUEL_OR}Chair", f"5.25 -5.4 {z4:.3f} 0 0 0"))
    world.append(make_include("f4_s404_chair_e", f"{FUEL_OR}Chair", f"6.85 -5.4 {z4:.3f} 0 0 3.14159"))
    world.append(make_actor("f4_s404_guest", "sitting", f"6.80 -5.4 {z4 + 0.58:.3f} 0 0 3.14159"))

    for lx, ly, name in ((0.0, 2.0, "f4_light_hub"), (5.0, -8.0, "f4_light_s")):
        world.append(make_point_light(name, f"{lx} {ly} {z4 + 2.9:.2f} 0 0 0", range_m="24"))

    # ------------------------------------------------------------------
    # 6. FLOOR 5: SKY BAR, VIP PENTHOUSE LOUNGE & WELLNESS SPA
    # ------------------------------------------------------------------
    z5 = FLOOR_Z[5]  # 14.125
    bar_wall_mat = make_material_el("0.18 0.20 0.26 1", "0.24 0.28 0.36 1", "0.3 0.3 0.3 1")
    neon_mat = make_material_el("0.0 0.85 1.0 1", "0.0 0.90 1.0 1", "0.5 0.5 0.5 1", emissive="0.0 0.72 0.95 1")
    spa_wall_mat = make_material_el("0.74 0.68 0.58 1", "0.84 0.78 0.68 1", "0.1 0.1 0.1 1")

    # Sky Bar Back Feature Wall + Glowing LED Strip
    building.append(make_box_link("f5_bar_feature_wall", f"{2.5 - BUILDING_OFFSET_X:.2f} 13.6 {z5 + 1.65:.3f} 0 0 0", "9.5 0.24 3.30", bar_wall_mat, collision=True))
    building.append(make_box_link("f5_bar_neon_accent", f"{2.5 - BUILDING_OFFSET_X:.2f} 13.46 {z5 + 2.25:.3f} 0 0 0", "8.8 0.04 0.08", neon_mat, collision=False))

    # Sky Bar Counters (rotated yaw=1.5708 so 2.4m runs along X, depth Y=1.6m -> Front edge Y=11.4-0.8=10.6)
    world.append(make_include("f5_bar_counter_w", f"{FUEL_OR}InformationCounter", f"1.3 11.4 {z5:.3f} 0 0 1.5708"))
    world.append(make_include("f5_bar_counter_e", f"{FUEL_OR}InformationCounter", f"3.8 11.4 {z5:.3f} 0 0 1.5708"))
    for idx, bx in enumerate((1.2, 2.2, 3.2, 4.2)):
        world.append(make_include(f"f5_bar_stool_{idx+1}", f"{FUEL_OR}Chair", f"{bx:.1f} 10.15 {z5:.3f} 0 0 1.5708"))
    world.append(make_include("f5_bar_bottle_1", f"{FUEL_OR}Beer", f"1.6 11.2 {z5 + 1.105:.3f} 0 0 0"))
    world.append(make_include("f5_bar_bottle_2", f"{FUEL_OR}Beer", f"2.8 11.2 {z5 + 1.105:.3f} 0 0 0"))
    world.append(make_include("f5_bar_cup_1", f"{FUEL_OR}Plastic Cup", f"3.9 11.2 {z5 + 1.105:.3f} 0 0 0"))
    world.append(make_actor("f5_sky_bartender", "stand", f"2.6 12.6 {z5 + 0.96:.3f} 0 0 -1.5708"))

    # West VIP Skyline Lounge (f5_lounge_nw stop at (-4.2, 5.5, pi))
    world.append(make_include("f5_lounge_table_nw", f"{FUEL_OR}Table Marble", f"-6.2 5.5 {z5:.3f} 0 0 0"))
    world.append(make_include("f5_lounge_sofa_nw", f"{FUEL_OR}Sofa", f"-8.0 5.5 {z5:.3f} 0 0 0"))
    world.append(make_include("f5_lounge_minisofa_n", f"{FUEL_OR}MiniSofa", f"-6.2 7.3 {z5:.3f} 0 0 -1.5708"))
    world.append(make_include("f5_lounge_chair_s", f"{FUEL_OR}VisitorChair", f"-6.2 3.7 {z5:.3f} 0 0 1.5708"))
    world.append(make_actor("f5_vip_guest_1", "sitting", f"-7.7 5.5 {z5 + 0.58:.3f} 0 0 0"))
    world.append(make_include("f5_lounge_table_sw", f"{FUEL_OR}Cafe table", f"-6.2 -3.8 {z5:.3f} 0 0 0"))
    world.append(make_include("f5_lounge_chair_sw1", f"{FUEL_OR}VisitorChair", f"-6.2 -2.95 {z5:.3f} 0 0 -1.5708"))
    world.append(make_include("f5_lounge_chair_sw2", f"{FUEL_OR}VisitorChair", f"-6.2 -4.65 {z5:.3f} 0 0 1.5708"))

    # East Wellness & Spa Sanctuary (gateway Y in [-1.8, +1.8] at X=6.5; f5_spa_reception at (9.0, 0.0, 0.0))
    add_corridor_wall(building, "f5_spa_screen_n", 6.40, 6.60, 1.80, 7.60, z5, 2.80, spa_wall_mat)
    add_corridor_wall(building, "f5_spa_screen_s", 6.40, 6.60, -7.60, -1.80, z5, 2.80, spa_wall_mat)
    world.append(make_include("f5_spa_desk", f"{FUEL_OR}InformationCounter", f"11.5 0.0 {z5:.3f} 0 0 3.14159"))
    world.append(make_include("f5_spa_vase", f"{FUEL_COLE}Sunken Vase", f"11.3 0.5 {z5 + 1.105:.3f} 0 0 0"))
    world.append(make_include("f5_spa_planter_n", f"{FUEL_GR}Ecoforms_Plant_Container_FB6_Tur", f"11.5 1.9 {z5:.3f} 0 0 0"))
    world.append(make_include("f5_spa_planter_s", f"{FUEL_GR}Ecoforms_Plant_Container_QP6CORAL", f"11.5 -1.9 {z5:.3f} 0 0 0"))
    world.append(make_include("f5_spa_daybed_n", f"{FUEL_OR}MiniSofa", f"11.5 5.5 {z5:.3f} 0 0 3.14159"))
    world.append(make_include("f5_spa_daybed_s", f"{FUEL_OR}MiniSofa", f"11.5 -5.5 {z5:.3f} 0 0 3.14159"))
    world.append(make_actor("f5_spa_attendant", "stand", f"12.7 0.0 {z5 + 0.96:.3f} 0 0 3.14159"))

    for lx, ly, name in ((0.0, 7.0, "f5_light_bar"), (5.0, -5.0, "f5_light_spa")):
        world.append(make_point_light(name, f"{lx} {ly} {z5 + 2.8:.2f} 0 0 0", diffuse="0.96 0.88 0.78 1", range_m="24"))

    # Write formatted SDF
    ET.indent(tree, space="  ")
    tree.write(V2_SDF_PATH, encoding="utf-8", xml_declaration=False)
    print(f"Generated: {V2_SDF_PATH}")

    # ------------------------------------------------------------------
    # 7. EMIT SYNCHRONIZED MULTI-FLOOR DESTINATION JSON
    # ------------------------------------------------------------------
    os.makedirs(V2_MAPS_DIR, exist_ok=True)
    destinations = {
        "meta": {
            "hotel_name": "The Grand Celeste Hotel v2 (5-Floor Multipurpose)",
            "world_name": "grand_luxury_hotel_v2_world",
            "transform": "mx = 8.0 - wy; my = wx; myaw = wyaw + pi/2",
            "elevator_joint_targets": {
                "1": -3.525,
                "2": 0.000,
                "3": 3.480,
                "4": 6.980,
                "5": 10.480,
            },
            "floor_z": {str(k): v for k, v in FLOOR_Z.items()},
            "floor_maps": {
                "1": "floor_1_lobby.yaml",
                "2": "floor_2_dining.yaml",
                "3": "floor_3_conference.yaml",
                "4": "floor_4_suites.yaml",
                "5": "floor_5_skylounge.yaml",
            },
        },
        "elevator_portals": {},
        "stations": {},
    }

    for fk in range(1, 6):
        z = FLOOR_Z[fk]
        destinations["elevator_portals"][str(fk)] = {
            "floor": fk,
            "z": z,
            "wait": _pose_entry(f"Elevator F{fk} Wait", fk, z, 0.0, -10.30, -math.pi / 2.0),
            "inside": _pose_entry(f"Elevator Cab (Floor {fk})", fk, z, 0.0, -13.50, math.pi / 2.0),
            "exit": _pose_entry(f"Elevator F{fk} Exit", fk, z, 0.0, -10.30, math.pi / 2.0),
        }

    station_defs = [
        # Floor 1: Grand Lobby, Lounge, Suite 101, Bistro
        ("f1_reception", "Lobby Concierge Desk", 1, -6.60, 5.50, 0.0, None),
        ("f1_lounge", "Lobby VIP Lounge", 1, -4.00, -4.20, -math.pi / 2.0, (-4.0, -6.0, FLOOR_Z[1] + 0.650)),
        ("f1_suite_101", "VIP Suite 101", 1, 11.40, 3.50, 0.0, (13.0, 3.5, FLOOR_Z[1] + 0.775)),
        ("f1_bistro", "Ground Bistro Lounge", 1, 7.00, -4.50, -math.pi / 2.0, (5.0, -6.0, FLOOR_Z[1] + 0.775)),

        # Floor 2: Grand Restaurant & Charging Dock (matching v1 exact verified destinations!)
        ("dock", "F2 Charging Dock", 2, 0.00, 8.00, -math.pi / 2.0, None),
        ("f2_kitchen", "F2 Executive Kitchen Pass", 2, -1.32, 7.15, math.pi, (-2.35, 7.15, 3.625 + 0.865)),
        ("f2_table_1", "Dining Table 1", 2, 1.85, 5.20, 0.0, (3.20, 5.20, 3.625 + 1.015)),
        ("f2_table_2", "Dining Table 2", 2, -3.20, 6.45, -math.pi / 2.0, (-3.20, 5.20, 3.625 + 1.015)),
        ("f2_table_3", "Dining Table 3", 2, -5.15, 1.00, math.pi, (-6.50, 1.00, 3.625 + 1.015)),
        ("f2_table_4", "VIP Center Table 4", 2, 0.00, 3.45, -math.pi / 2.0, (0.00, 1.00, 3.625 + 1.015)),
        ("f2_table_5", "Dining Table 5", 2, 1.70, -3.50, 0.0, (3.20, -3.50, 3.625 + 1.015)),
        ("f2_table_6", "Cafe Table 6", 2, -3.20, -2.25, -math.pi / 2.0, (-3.20, -3.50, 3.625 + 0.775)),
        ("f2_bar", "F2 Skybar Counter", 2, 5.20, 1.25, 0.0, (7.30, 1.25, 3.625 + 1.100)),

        # Floor 3: Conference, Study & Banquet
        ("f3_conference_a", "Conference Hall A", 3, 3.00, 11.20, math.pi / 2.0, (3.00, 12.80, FLOOR_Z[3] + 1.015)),
        ("f3_podium_coffee", "Executive Podium", 3, -4.50, 12.20, math.pi / 2.0, (-4.50, 14.20, FLOOR_Z[3] + 1.100)),
        ("f3_study_west", "Business Study Lounge", 3, -5.30, 2.00, math.pi, (-7.00, 2.00, FLOOR_Z[3] + 0.775)),
        ("f3_banquet_east", "Banquet Catering Pass", 3, 12.20, 0.00, 0.0, (14.40, 0.00, FLOOR_Z[3] + 0.865)),

        # Floor 4: Guest Suites 401-404 & Pantry
        ("f4_pantry", "F4 Housekeeping Pantry", 4, 0.00, 13.60, math.pi / 2.0, (0.00, 15.60, FLOOR_Z[4] + 0.865)),
        ("f4_suite_401", "Guest Suite 401", 4, -5.35, 4.55, math.pi / 2.0, (-5.35, 6.00, FLOOR_Z[4] + 0.775)),
        ("f4_suite_402", "Royal Suite 402", 4, 6.05, 4.55, math.pi / 2.0, (6.05, 6.00, FLOOR_Z[4] + 0.775)),
        ("f4_suite_403", "Guest Suite 403", 4, -5.35, -3.95, -math.pi / 2.0, (-5.35, -5.40, FLOOR_Z[4] + 0.775)),
        ("f4_suite_404", "Guest Suite 404", 4, 6.05, -3.95, -math.pi / 2.0, (6.05, -5.40, FLOOR_Z[4] + 0.775)),

        # Floor 5: Penthouse Sky Bar, VIP Lounge & Wellness Spa
        ("f5_sky_bar", "Penthouse Sky Bar", 5, -0.80, 9.50, math.pi / 2.0, (1.30, 11.10, FLOOR_Z[5] + 1.100)),
        ("f5_lounge_nw", "Skyline VIP Lounge", 5, -4.20, 5.50, math.pi, (-6.20, 5.50, FLOOR_Z[5] + 0.650)),
        ("f5_spa_reception", "Wellness Spa Desk", 5, 9.00, 0.00, 0.0, (11.50, 0.00, FLOOR_Z[5] + 1.100)),
    ]

    for sid, label, fk, wx, wy, wyaw, drop_top in station_defs:
        entry = _pose_entry(label, fk, FLOOR_Z[fk], wx, wy, wyaw)
        if drop_top is not None:
            entry["table_drop_world"] = [round(drop_top[0], 4), round(drop_top[1], 4), round(drop_top[2], 4)]
        destinations["stations"][sid] = entry

    with open(V2_DEST_JSON, "w", encoding="utf-8") as f:
        json.dump(destinations, f, indent=2)
    print(f"Generated: {V2_DEST_JSON}")


def _pose_entry(label, floor, z, wx, wy, wyaw):
    mx, my, myaw = world_to_map(wx, wy, wyaw)
    return {
        "label": label,
        "floor": floor,
        "z": z,
        "x": mx,
        "y": my,
        "yaw": myaw,
        "wx": round(wx, 4),
        "wy": round(wy, 4),
        "wyaw": round(wyaw, 4),
    }


if __name__ == "__main__":
    build_world()

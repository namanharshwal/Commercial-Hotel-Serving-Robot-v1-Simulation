#!/usr/bin/env python3
# Commercial Hotel Serving Robot v2 — Autonomous 5-Floor Gazebo & ROS 2 Simulation
# Copyright (c) 2026 Naman Harshwal. All Rights Reserved.
# Lead Robotics, Software & Simulation Developer : Naman Harshwal <namanharshwal@gmail.com>
# Hardware, Mechanical Design & Roboroid Owner   : Rajkumar Rao
# License: Proprietary — All Rights Reserved (see LICENSE)
"""
Generate synchronized 0.05 m/px ROS 2 occupancy grid maps (.pgm + .yaml) for all
5 floors of The Grand Celeste Hotel v2 by slicing the 3D collision geometry of
`grand_luxury_hotel_v2.sdf`, and mathematically verify obstacle clearance &
BFS navigation reachability for every multi-floor station and elevator portal.
"""

import collections
import glob
import json
import math
import os
import xml.etree.ElementTree as ET


REPO_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
V2_SDF_PATH = os.path.join(
    REPO_ROOT, "src", "nammy_gazebo", "worlds", "grand_luxury_hotel_v2.sdf"
)
ELEV_SDF_PATH = os.path.join(
    REPO_ROOT, "src", "nammy_gazebo", "models", "hotel_panoramic_elevator", "model.sdf"
)
LOCAL_MODELS_DIR = os.path.join(REPO_ROOT, "src", "nammy_gazebo", "models")
FUEL_ROOT = os.path.expanduser("~/.gz/fuel/fuel.gazebosim.org")
V2_MAPS_DIR = os.path.join(REPO_ROOT, "maps", "v2")
DEST_JSON = os.path.join(V2_MAPS_DIR, "multifloor_destinations_v2.json")

# Unified map specification shared identically across all 5 floors:
# mx = 8.0 - wy  -> [-10.0 .. +26.0] (width = 720 px)
# my = wx        -> [-11.0 .. +17.0] (height = 560 px)
RES = 0.050
ORIGIN_X = -10.0
ORIGIN_Y = -11.0
WIDTH = 720
HEIGHT = 560

FLOOR_DEFS = {
    1: ("floor_1_lobby", 0.120),
    2: ("floor_2_dining", 3.645),
    3: ("floor_3_conference", 7.125),
    4: ("floor_4_suites", 10.625),
    5: ("floor_5_skylounge", 14.125),
}

SKIP_MODELS = {
    "city_ground",
    "hotel_entrance_plaza",
    "nammy_robot",
    "city_tower_north",
    "city_tower_south",
    "city_commercial_east",
    "f2_robot_docking_pad",
    "f2_robot_charging_station",  # low deck strip driven onto by robot
    "dock",
}

SKIP_FUEL_PARTS = (
    "Beer",
    "Bowl",
    "Plastic Cup",
    "BAGEL_WITH_CHEESE",
    "Room_Essentials",
    "STEAK_SET",
    "Threshold_Porcelain",
    "Sunken Vase",
)


def parse_pose(pose_str: str):
    vals = [float(x) for x in (pose_str or "0 0 0 0 0 0").split()]
    while len(vals) < 6:
        vals.append(0.0)
    return vals[:6]


def compose_xy_yaw(px, py, pz, pyaw, lx, ly, lz, lyaw):
    """Compose planar yaw + z translation (ignoring tiny roll/pitch < 1e-3)."""
    c = math.cos(pyaw)
    s = math.sin(pyaw)
    wx = px + c * lx - s * ly
    wy = py + s * lx + c * ly
    wz = pz + lz
    wyaw = pyaw + lyaw
    return wx, wy, wz, wyaw


def resolve_model_sdf(uri: str):
    if uri.startswith("model://"):
        name = uri[len("model://") :]
        cand = os.path.join(LOCAL_MODELS_DIR, name, "model.sdf")
        if os.path.exists(cand):
            return cand
    if "fuel.gazebosim.org" in uri:
        # e.g. https://fuel.gazebosim.org/1.0/OpenRobotics/models/Cafe table
        parts = uri.split("/models/")
        if len(parts) == 2:
            org = parts[0].split("/")[-1].lower()
            mname = parts[1].lower()
            cands = sorted(glob.glob(os.path.join(FUEL_ROOT, org, "models", mname, "*", "model.sdf")))
            if cands:
                return cands[-1]
    return None


def extract_collision_prisms_from_sdf(sdf_path: str, ignore_door_leaves: bool = False):
    """Return list of (lx, ly, lz, lyaw, shape_type, sx, sy, sz) in model root frame."""
    tree = ET.parse(sdf_path)
    root = tree.getroot()
    model = root.find("model")
    if model is None:
        return []
    prisms = []
    for link in model.findall("link"):
        lname = link.attrib.get("name", "")
        if ignore_door_leaves and ("_door_" in lname or lname.startswith("cab_door")):
            continue
        lp_x, lp_y, lp_z, _, _, lp_yaw = parse_pose(link.findtext("pose", "0 0 0 0 0 0"))
        # For elevator cabin_link in default model frame, use shaft interior walls relative to world (0,-13.5)
        for col in link.findall("collision"):
            cp_x, cp_y, cp_z, _, _, cp_yaw = parse_pose(col.findtext("pose", "0 0 0 0 0 0"))
            wx, wy, wz, wyaw = compose_xy_yaw(lp_x, lp_y, lp_z, lp_yaw, cp_x, cp_y, cp_z, cp_yaw)
            box_el = col.find("./geometry/box/size")
            cyl_el = col.find("./geometry/cylinder")
            mesh_el = col.find("./geometry/mesh")
            if box_el is not None:
                sx, sy, sz = [float(v) for v in box_el.text.split()]
                prisms.append((wx, wy, wz, wyaw, "box", sx, sy, sz, f"{lname}:{col.attrib.get('name', '')}"))
            elif cyl_el is not None:
                r = float(cyl_el.findtext("radius", "0.1"))
                h = float(cyl_el.findtext("length", "1.0"))
                prisms.append((wx, wy, wz, wyaw, "cyl", r, r, h, f"{lname}:{col.attrib.get('name', '')}"))
            elif mesh_el is not None:
                # Approximate small planter/plant meshes (~0.36m dia, 0.45m height)
                prisms.append((wx, wy, wz + 0.22, wyaw, "cyl", 0.20, 0.20, 0.45, f"{lname}:{col.attrib.get('name', '')}"))
    return prisms


def collect_world_prisms():
    tree = ET.parse(V2_SDF_PATH)
    world = tree.getroot().find("world")
    prisms = []  # (wx, wy, wz, wyaw, shape, sx, sy, sz, tag)

    # 1. Explicit <model> blocks (including grand_celeste_hotel_building and custom models)
    for model in world.findall("model"):
        mname = model.attrib.get("name", "")
        if mname in SKIP_MODELS:
            continue
        mp_x, mp_y, mp_z, _, _, mp_yaw = parse_pose(model.findtext("pose", "0 0 0 0 0 0"))
        for link in model.findall("link"):
            lname = link.attrib.get("name", "")
            # Floor 2 mezzanine trim / ground slabs won't fall into sensor Z slice anyway,
            # EXCEPT canopy columns outside building stay cleanly outside map bounds.
            lp_x, lp_y, lp_z, _, _, lp_yaw = parse_pose(link.findtext("pose", "0 0 0 0 0 0"))
            for col in link.findall("collision"):
                cp_x, cp_y, cp_z, _, _, cp_yaw = parse_pose(col.findtext("pose", "0 0 0 0 0 0"))
                tx, ty, tz, tyaw = compose_xy_yaw(lp_x, lp_y, lp_z, lp_yaw, cp_x, cp_y, cp_z, cp_yaw)
                wx, wy, wz, wyaw = compose_xy_yaw(mp_x, mp_y, mp_z, mp_yaw, tx, ty, tz, tyaw)
                box_el = col.find("./geometry/box/size")
                cyl_el = col.find("./geometry/cylinder")
                if box_el is not None:
                    sx, sy, sz = [float(v) for v in box_el.text.split()]
                    prisms.append((wx, wy, wz, wyaw, "box", sx, sy, sz, f"{mname}:{lname}"))
                elif cyl_el is not None:
                    r = float(cyl_el.findtext("radius", "0.1"))
                    h = float(cyl_el.findtext("length", "1.0"))
                    prisms.append((wx, wy, wz, wyaw, "cyl", r, r, h, f"{mname}:{lname}"))

    # 2. Included Fuel & local models
    cache = {}
    for inc in world.findall("include"):
        iname = inc.findtext("name", "").strip()
        uri = inc.findtext("uri", "").strip()
        if iname in SKIP_MODELS or any(tok in uri for tok in SKIP_FUEL_PARTS):
            continue
        ip_x, ip_y, ip_z, _, _, ip_yaw = parse_pose(inc.findtext("pose", "0 0 0 0 0 0"))
        sdf_path = resolve_model_sdf(uri)
        if not sdf_path:
            print(f"WARNING: could not resolve SDF for {iname} ({uri})")
            continue
        is_elev = iname == "hotel_panoramic_elevator"
        if (sdf_path, is_elev) not in cache:
            cache[(sdf_path, is_elev)] = extract_collision_prisms_from_sdf(
                sdf_path, ignore_door_leaves=is_elev
            )
        for lx, ly, lz, lyaw, shape, sx, sy, sz, tag in cache[(sdf_path, is_elev)]:
            # For elevator cabin walls, duplicate cab outer envelope on EVERY floor's slice so cab walls always match AMCL/costmap!
            if is_elev and tag.startswith("cabin_link:"):
                if "floor" in tag or "ceiling" in tag or "roof" in tag:
                    continue
                for fk, (_, fz) in FLOOR_DEFS.items():
                    wx, wy, wz, wyaw = compose_xy_yaw(ip_x, ip_y, fz - 3.645, ip_yaw, lx, ly, lz, lyaw)
                    prisms.append((wx, wy, wz, wyaw, shape, sx, sy, sz, f"{iname}:f{fk}_{tag}"))
            else:
                wx, wy, wz, wyaw = compose_xy_yaw(ip_x, ip_y, ip_z, ip_yaw, lx, ly, lz, lyaw)
                prisms.append((wx, wy, wz, wyaw, shape, sx, sy, sz, f"{iname}:{tag}"))

    return prisms


def world_to_px(wx: float, wy: float):
    mx = 8.0 - wy
    my = wx
    px = int(math.floor((mx - ORIGIN_X) / RES))
    py_from_bottom = int(math.floor((my - ORIGIN_Y) / RES))
    row = (HEIGHT - 1) - py_from_bottom
    return row, px


def rasterize_prism(grid, wx, wy, wyaw, shape, sx, sy):
    """Paint obstacle pixels (= 0) onto grid using exact rotated footprint."""
    c = math.cos(wyaw)
    s = math.sin(wyaw)
    if shape == "cyl":
        bound = sx + RES
        hx = sx
        hy = sx
    else:
        hx = 0.5 * sx
        hy = 0.5 * sy
        bound = abs(c) * hx + abs(s) * hy + abs(s) * hx + abs(c) * hy + RES

    # Bounding box in world XY
    wxmin, wxmax = wx - bound, wx + bound
    wymin, wymax = wy - bound, wy + bound

    # Convert world bounds to grid bounds
    mx_min, mx_max = 8.0 - wymax, 8.0 - wymin
    my_min, my_max = wxmin, wxmax

    px0 = max(0, int(math.floor((mx_min - ORIGIN_X) / RES)))
    px1 = min(WIDTH - 1, int(math.ceil((mx_max - ORIGIN_X) / RES)))
    pyb0 = max(0, int(math.floor((my_min - ORIGIN_Y) / RES)))
    pyb1 = min(HEIGHT - 1, int(math.ceil((my_max - ORIGIN_Y) / RES)))

    for pyb in range(pyb0, pyb1 + 1):
        row = HEIGHT - 1 - pyb
        my = ORIGIN_Y + (pyb + 0.5) * RES
        cw_x = my
        for col in range(px0, px1 + 1):
            mx = ORIGIN_X + (col + 0.5) * RES
            cw_y = 8.0 - mx
            dx = cw_x - wx
            dy = cw_y - wy
            # Rotate into prism local coordinates
            lx = c * dx + s * dy
            ly = -s * dx + c * dy
            if shape == "cyl":
                if lx * lx + ly * ly <= (hx + 0.02) ** 2:
                    grid[row * WIDTH + col] = 0
            else:
                if abs(lx) <= hx + 0.015 and abs(ly) <= hy + 0.015:
                    grid[row * WIDTH + col] = 0


def render_floor_map(floor_num: int, name: str, z_walk: float, prisms):
    z_slice_min = z_walk + 0.06
    z_slice_max = z_walk + 1.50
    grid = bytearray([205] * (WIDTH * HEIGHT))

    # 1. Mark interior floor slab as FREE (254)
    for row in range(HEIGHT):
        pyb = HEIGHT - 1 - row
        my = ORIGIN_Y + (pyb + 0.5) * RES
        wx = my
        for col in range(WIDTH):
            mx = ORIGIN_X + (col + 0.5) * RES
            wy = 8.0 - mx
            in_building = (-9.85 <= wx <= 15.85) and (-16.85 <= wy <= 16.85)
            in_elev_cab = (-1.18 <= wx <= 1.18) and (-14.70 <= wy <= -12.15)
            in_f3_atrium = (floor_num == 3) and (-3.00 <= wx <= 9.00) and (-8.00 <= wy <= 8.00)
            if (in_building or in_elev_cab) and not in_f3_atrium:
                grid[row * WIDTH + col] = 254

    # 2. Rasterize obstacles intersecting [z_slice_min, z_slice_max]
    hit_count = 0
    for wx, wy, wz, wyaw, shape, sx, sy, sz, tag in prisms:
        z_bot = wz - 0.5 * sz
        z_top = wz + 0.5 * sz
        # Ignore thin slab tops (height <= 0.03) and ceiling/floor slabs
        if "slab" in tag or "parquet" in tag or "carpet" in tag or "trim" in tag or "mat" in tag:
            continue
        if "cab_floor" in tag or "cab_ceiling" in tag or "cab_roof" in tag:
            continue
        if z_top < z_slice_min or z_bot > z_slice_max:
            continue
        # On Floor 2, check f2_docking_station_backdrop / charging terminal (keep rear wall obstacle, ignore tiny floor dock base)
        if "f2_robot_docking_pad" in tag:
            continue
        rasterize_prism(grid, wx, wy, wyaw, shape, sx, sy)
        hit_count += 1

    # Write PGM P5 binary
    pgm_path = os.path.join(V2_MAPS_DIR, f"{name}.pgm")
    yaml_path = os.path.join(V2_MAPS_DIR, f"{name}.yaml")
    with open(pgm_path, "wb") as f:
        f.write(f"P5\n{WIDTH} {HEIGHT}\n255\n".encode("ascii"))
        f.write(grid)

    yaml_content = (
        f"image: {name}.pgm\n"
        f"mode: trinary\n"
        f"resolution: {RES:.3f}\n"
        f"origin: [{ORIGIN_X:.3f}, {ORIGIN_Y:.3f}, 0.0]\n"
        f"negate: 0\n"
        f"occupied_thresh: 0.65\n"
        f"free_thresh: 0.196\n"
    )
    with open(yaml_path, "w", encoding="utf-8") as f:
        f.write(yaml_content)

    print(f"Floor {floor_num} ({name}): rendered {hit_count} obstacle primitives -> {pgm_path}")
    return grid


def verify_navigation_clearance_and_bfs(grids):
    """
    For each floor:
      1. Verify minimum distance to any non-free cell (occupied 0 or unknown 205)
         at every station + elevator wait/inside/exit pose.
      2. Compute walkable free mask with 0.42m robot radius erosion (8.4 px)
         and verify BFS connectivity from elevator_wait to ALL destinations + elevator_inside!
    """
    with open(DEST_JSON, "r", encoding="utf-8") as f:
        dest = json.load(f)

    radius_cells = int(math.ceil(0.42 / RES))  # 9 cells = 0.45m (> 0.42m robot radius!)
    r2_limit = (0.42 / RES) ** 2

    all_ok = True
    for fk, (fname, _) in FLOOR_DEFS.items():
        grid = grids[fk]
        # Build obstacle distance & walkability via multi-source BFS from all non-free cells
        dist_sq = [10**9] * (WIDTH * HEIGHT)
        q = collections.deque()
        for idx, val in enumerate(grid):
            if val != 254:
                dist_sq[idx] = 0
                q.append(idx)

        # Accurate Euclidean clearance by local window check around query points;
        # build eroded navigable boolean map with exact 0.42m disk check around occupied cells
        # Since non-free cells exist, mark blocked within radius 0.42m
        blocked = bytearray(WIDTH * HEIGHT)
        offsets = []
        for dr in range(-radius_cells, radius_cells + 1):
            for dc in range(-radius_cells, radius_cells + 1):
                if dr * dr + dc * dc <= r2_limit:
                    offsets.append((dr, dc))
        for r in range(HEIGHT):
            row_off = r * WIDTH
            for c in range(WIDTH):
                if grid[row_off + c] != 254:
                    for dr, dc in offsets:
                        rr, cc = r + dr, c + dc
                        if 0 <= rr < HEIGHT and 0 <= cc < WIDTH:
                            blocked[rr * WIDTH + cc] = 1

        # BFS reachable region from Floor k's elevator_wait pose
        ew = dest["elevator_portals"][str(fk)]["wait"]
        sr, sc = world_to_px(ew["wx"], ew["wy"])
        reachable = bytearray(WIDTH * HEIGHT)
        if not blocked[sr * WIDTH + sc]:
            bfs = collections.deque([(sr, sc)])
            reachable[sr * WIDTH + sc] = 1
            while bfs:
                cr, cc = bfs.popleft()
                for dr, dc in ((-1, 0), (1, 0), (0, -1), (0, 1)):
                    nr, nc = cr + dr, cc + dc
                    if 0 <= nr < HEIGHT and 0 <= nc < WIDTH:
                        nidx = nr * WIDTH + nc
                        if not blocked[nidx] and not reachable[nidx]:
                            reachable[nidx] = 1
                            bfs.append((nr, nc))

        def min_clearance_m(wx, wy):
            qr, qc = world_to_px(wx, wy)
            best = 99.0
            for dr in range(-40, 41):
                rr = qr + dr
                if not (0 <= rr < HEIGHT):
                    continue
                for dc in range(-40, 41):
                    cc = qc + dc
                    if 0 <= cc < WIDTH and grid[rr * WIDTH + cc] != 254:
                        d = math.hypot(dr, dc) * RES
                        if d < best:
                            best = d
            return best, qr, qc

        # Check elevator portals + all stations on this floor
        checks = [
            (f"f{fk}_elev_wait", dest["elevator_portals"][str(fk)]["wait"]),
            (f"f{fk}_elev_inside", dest["elevator_portals"][str(fk)]["inside"]),
        ]
        for sid, st in dest["stations"].items():
            if st["floor"] == fk:
                checks.append((sid, st))

        print(f"\n--- FLOOR {fk} AUDIT ({fname}) ---")
        for cid, pose in checks:
            clr, qr, qc = min_clearance_m(pose["wx"], pose["wy"])
            is_free = grid[qr * WIDTH + qc] == 254
            is_reach = bool(reachable[qr * WIDTH + qc])
            status = "OK" if (is_free and clr >= 0.48 and is_reach) else "FAIL"
            if status != "OK":
                all_ok = False
            print(
                f"  [{status}] {cid:20s} world=({pose['wx']:+6.2f},{pose['wy']:+6.2f}) "
                f"map=({pose['x']:+6.2f},{pose['y']:+6.2f}) clearance={clr:.2f}m reach={is_reach}"
            )

    if not all_ok:
        raise RuntimeError("One or more Floor v2 waypoints failed clearance/BFS reachability audit!")
    print("\nALL 5 FLOORS PASSED 0.42m CLEARANCE & BFS REACHABILITY AUDIT!")


def main():
    os.makedirs(V2_MAPS_DIR, exist_ok=True)
    prisms = collect_world_prisms()
    print(f"Collected {len(prisms)} 3D collision prisms from grand_luxury_hotel_v2.sdf")
    grids = {}
    for fk, (fname, z_walk) in FLOOR_DEFS.items():
        grids[fk] = render_floor_map(fk, fname, z_walk, prisms)
    verify_navigation_clearance_and_bfs(grids)


if __name__ == "__main__":
    main()

#!/usr/bin/env python3
"""W2.54-B2-D asset builder.

Generates:
  models/b2d_bin_<sku>/              reusable per-SKU box templates
  models/b2d_inst_<instance>/        per-instance boxes used by the gallery
  models/b2d_placard_empty_<id>/     empty-slot placards (markers 0-3)
  models/b2d_shelf_bay/              1.2 m single-bay, 3-level shelf
  models/b2d_pallet/                 1.2 x 1.0 m pallet
  worlds/b2d_asset_gallery.sdf       standalone display world
  reports/build_summary.json
  reports/sku_table.csv
  reports/gallery_instances.json

Design constraints:
  * All geometry is primitive boxes; no texture maps (headless ogre2 renders
    textured PBR black in this workspace, see W2.50 evidence).
  * ArUco patterns are geometry-built and read from config/aruco_patterns.json.
  * Box models are dynamic (collision + inertia). Shelf/pallet/placards are static.
  * The production world and W2.50/W2.53 files are never written.
"""
import argparse
import csv
import json
import math
import re
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parents[1]

# geometry constants shared with the W2.50 plate construction
BACK_T = 0.002
PLATE_T = 0.006
CELL_T = 0.003
FRAME_EXTRA = 0.012
WHITE = (0.95, 0.95, 0.95, 1.0)
BLACK = (0.02, 0.02, 0.02, 1.0)
FRAME_DARK = (0.03, 0.03, 0.03, 1.0)
SKU_MATERIALS = {}


def f(x, nd=6):
    s = f"{float(x):.{nd}f}".rstrip("0").rstrip(".")
    return s if s not in ("", "-0") else "0"


def vec(values):
    return " ".join(f(v) for v in values)


def pose_vec(values):
    """SDFormat 1.9 pose is 6 numbers; accept a 3-vector and pad rotation."""
    vals = list(values)
    if len(vals) == 3:
        vals.extend([0, 0, 0])
    return vec(vals)


def slug(text):
    return re.sub(r"[^a-z0-9]+", "_", str(text).lower()).strip("_")


def load_yaml(path):
    with open(path, encoding="utf-8") as fh:
        return yaml.safe_load(fh)


def material_xml(rgba, specular=0.0):
    r, g, b, a = rgba
    return (
        "<material>"
        f"<ambient>{f(r)} {f(g)} {f(b)} {f(a)}</ambient>"
        f"<diffuse>{f(r)} {f(g)} {f(b)} {f(a)}</diffuse>"
        f"<specular>{f(specular)} {f(specular)} {f(specular)} 1</specular>"
        "<emissive>0 0 0 1</emissive>"
        "</material>"
    )


def visual(name, size, pose, rgba, specular=0.0):
    return (
        f'      <visual name="{name}">\n'
        f"        <pose>{pose_vec(pose)}</pose>\n"
        f"        <geometry><box><size>{vec(size)}</size></box></geometry>\n"
        f"        {material_xml(rgba, specular)}\n"
        f"      </visual>"
    )


def collision(name, size, pose, mu, mu2):
    return (
        f'      <collision name="{name}">\n'
        f"        <pose>{pose_vec(pose)}</pose>\n"
        f"        <geometry><box><size>{vec(size)}</size></box></geometry>\n"
        f"        <surface><friction><ode><mu>{f(mu)}</mu><mu2>{f(mu2)}</mu2></ode></friction></surface>\n"
        f"      </collision>"
    )


def inertial_xml(mass, dims):
    lx, wy, hz = dims
    ixx = mass / 12.0 * (wy * wy + hz * hz)
    iyy = mass / 12.0 * (lx * lx + hz * hz)
    izz = mass / 12.0 * (lx * lx + wy * wy)
    return (
        "      <inertial>\n"
        f"        <mass>{f(mass)}</mass>\n"
        "        <inertia>\n"
        f"          <ixx>{f(ixx)}</ixx><ixy>0</ixy><ixz>0</ixz>\n"
        f"          <iyy>{f(iyy)}</iyy><iyz>0</iyz>\n"
        f"          <izz>{f(izz)}</izz>\n"
        "        </inertia>\n"
        "      </inertial>"
    )


def accent(rgba):
    rgb = list(rgba[:3])
    if max(rgb) < 0.15:
        return [min(1.0, c + 0.14) for c in rgb] + [1.0]
    return [min(1.0, c * 0.62 + 0.05) for c in rgb] + [1.0]


def dark(rgba):
    return [max(0.0, c * 0.35) for c in rgba[:3]] + [1.0]


def plate_center_for_box(dims, label):
    lx, wy, hz = dims
    side = label["side"]
    z = label.get("center_z_m", 0.0)
    off = BACK_T + PLATE_T / 2.0
    return {
        "-x": (-lx / 2.0 - off, 0.0, z),
        "+x": (lx / 2.0 + off, 0.0, z),
        "-y": (0.0, -wy / 2.0 - off, z),
        "+y": (0.0, wy / 2.0 + off, z),
    }[side]


def plate_visuals(prefix, plate_center, facing, pattern, marker_size, plate_margin,
                  frame=True):
    """White plate + dark backplate + geometric ArUco modules.

    plate_center is the centre of the white plate (and of the marker pattern in
    the tangent plane). The body front is derived from it. This works for both a
    box label (plate outside the body) and a standalone placard (plate at origin).
    """
    pc = list(plate_center)
    outward = {"-x": (-1, 0, 0), "+x": (1, 0, 0), "-y": (0, -1, 0), "+y": (0, 1, 0)}[facing]
    body_front = [pc[i] - outward[i] * (BACK_T + PLATE_T / 2.0) for i in range(3)]
    back_center = [body_front[i] + outward[i] * BACK_T / 2.0 for i in range(3)]
    module_center = [body_front[i] + outward[i] * (BACK_T + PLATE_T + CELL_T / 2.0) for i in range(3)]
    plate_size = marker_size + 2.0 * plate_margin
    frame_size = plate_size + FRAME_EXTRA

    if facing in ("-x", "+x"):
        plate_dims = (PLATE_T, plate_size, plate_size)
        frame_dims = (BACK_T, frame_size, frame_size)
    else:
        plate_dims = (plate_size, PLATE_T, plate_size)
        frame_dims = (frame_size, BACK_T, frame_size)

    out = []
    if frame:
        out.append(visual(f"{prefix}_frame", frame_dims, back_center, FRAME_DARK))
    out.append(visual(f"{prefix}_base", plate_dims, pc, WHITE, 0.04))

    mod = marker_size / 6.0
    for r in range(6):
        for c in range(6):
            if not pattern[r][c]:
                continue
            z = pc[2] + (marker_size / 2.0 - (r + 0.5) * mod)
            if facing == "-x":
                x, y = module_center[0], pc[1] + (marker_size / 2.0 - (c + 0.5) * mod)
                dims = (CELL_T, mod, mod)
            elif facing == "+x":
                x, y = module_center[0], pc[1] + ((c + 0.5) * mod - marker_size / 2.0)
                dims = (CELL_T, mod, mod)
            elif facing == "-y":
                x, y = pc[0] + ((c + 0.5) * mod - marker_size / 2.0), module_center[1]
                dims = (mod, CELL_T, mod)
            else:
                x, y = pc[0] + (marker_size / 2.0 - (c + 0.5) * mod), module_center[1]
                dims = (mod, CELL_T, mod)
            out.append(visual(f"{prefix}_m{r}{c}", dims, (x, y, z), BLACK))
    return "\n".join(out)


def box_visuals(sku):
    """Body + style details + marker plate. All details are geometry-only."""
    dims = sku["dimensions_m"]
    lx, wy, hz = float(dims["x"]), float(dims["y"]), float(dims["z"])
    base = sku["color"]["rgba"]
    acc = accent(base)
    dk = dark(base)
    feat = sku["features"]
    mat = sku["material"]
    spec = {"plastic": 0.08, "metal": 0.55, "cardboard": 0.03}[mat]
    label = sku["label"]

    out = [visual("body", (lx, wy, hz), (0, 0, 0), base, spec)]

    # top/bottom rim bands
    for zsign in (-1, 1):
        z = zsign * (hz / 2.0 - 0.007)
        out.append(visual(f"rim_x_{zsign}", (lx, 0.018, 0.014), (0, wy / 2.0 - 0.009, z), acc, spec))
        out.append(visual(f"rim_xn_{zsign}", (lx, 0.018, 0.014), (0, -wy / 2.0 + 0.009, z), acc, spec))
        out.append(visual(f"rim_y_{zsign}", (0.018, wy - 0.036, 0.014), (lx / 2.0 - 0.009, 0, z), acc, spec))
        out.append(visual(f"rim_yn_{zsign}", (0.018, wy - 0.036, 0.014), (-lx / 2.0 + 0.009, 0, z), acc, spec))

    if feat.get("lid_line"):
        z = hz / 2.0 - 0.03
        out.append(visual("lid_cap", (lx - 0.02, wy - 0.02, 0.008), (0, 0, hz / 2.0 - 0.004), acc, spec))
        out.append(visual("lid_line_x", (lx, 0.004, 0.006), (0, wy / 2.0 + 0.001, z), dk, spec))
        out.append(visual("lid_line_xn", (lx, 0.004, 0.006), (0, -wy / 2.0 - 0.001, z), dk, spec))
        out.append(visual("lid_line_y", (0.004, wy, 0.006), (lx / 2.0 + 0.001, 0, z), dk, spec))
        out.append(visual("lid_line_yn", (0.004, wy, 0.006), (-lx / 2.0 - 0.001, 0, z), dk, spec))

    if feat.get("corner_posts"):
        for sx in (-1, 1):
            for sy in (-1, 1):
                out.append(visual(
                    f"post_{sx}_{sy}", (0.022, 0.022, hz - 0.04),
                    (sx * (lx / 2.0 - 0.010), sy * (wy / 2.0 - 0.010), 0), acc, spec))

    if feat.get("corner_bumpers"):
        for sx in (-1, 1):
            for sy in (-1, 1):
                for sz in (-1, 1):
                    out.append(visual(
                        f"bumper_{sx}_{sy}_{sz}", (0.03, 0.03, 0.03),
                        (sx * (lx / 2.0 - 0.013), sy * (wy / 2.0 - 0.013), sz * (hz / 2.0 - 0.013)),
                        dk, spec))

    # front ribs sit outside the label plate; a single rib goes on the back
    n_ribs = int(feat.get("ribs", 0))
    plate_center = plate_center_for_box((lx, wy, hz), label)
    plate_size = float(label["marker_size_m"]) + 2.0 * float(label["plate_margin_m"])
    rib_h = hz - 0.12
    if n_ribs >= 2 and rib_h >= 0.05:
        rib_y = plate_size / 2.0 + 0.03
        if rib_y + 0.01 <= wy / 2.0 - 0.005:
            for sy in (-1, 1):
                out.append(visual(
                    f"rib_front_{sy}", (0.012, 0.02, rib_h),
                    (-lx / 2.0 - 0.004, sy * rib_y, 0), acc, spec))
    if n_ribs == 1 and rib_h >= 0.05:
        out.append(visual("rib_back", (0.012, 0.02, rib_h), (lx / 2.0 + 0.004, 0, 0), acc, spec))
    elif n_ribs >= 3 and rib_h >= 0.05:
        out.append(visual("rib_back", (0.012, 0.02, rib_h), (lx / 2.0 + 0.004, 0, 0), acc, spec))

    if feat.get("side_handles") and hz >= 0.16:
        hz_handle = 0.035 if hz >= 0.22 else 0.025
        z = hz / 2.0 - 0.055
        hx = min(0.12, lx * 0.5)
        for sy in (-1, 1):
            out.append(visual(
                f"handle_{sy}", (hx, 0.008, hz_handle),
                (0, sy * (wy / 2.0 + 0.003), z), dk, spec))

    if feat.get("front_frame"):
        for sy in (-1, 1):
            out.append(visual(
                f"frame_v_{sy}", (0.006, 0.02, hz - 0.04),
                (-lx / 2.0 - 0.002, sy * (wy / 2.0 - 0.02), 0), dk, spec))
        for sz in (-1, 1):
            out.append(visual(
                f"frame_h_{sz}", (0.006, wy - 0.04, 0.02),
                (-lx / 2.0 - 0.002, 0, sz * (hz / 2.0 - 0.02)), dk, spec))

    if feat.get("rivets"):
        for sy in (-1, 1):
            for sz in (-1, 1):
                out.append(visual(
                    f"rivet_{sy}_{sz}", (0.004, 0.012, 0.012),
                    (-lx / 2.0 - 0.002, sy * (wy / 2.0 - 0.03), sz * (hz / 2.0 - 0.03)),
                    dk, spec))

    if feat.get("top_handle_recess"):
        out.append(visual("handle_recess", (min(0.14, lx * 0.3), 0.04, 0.006),
                          (0, 0, hz / 2.0 - 0.003), dk, spec))
        out.append(visual("handle_bar", (min(0.10, lx * 0.22), 0.012, 0.006),
                          (0, 0, hz / 2.0 + 0.001), acc, spec))

    if feat.get("tape_strip"):
        out.append(visual("tape", (lx * 0.9, 0.05, 0.002), (0, 0, hz / 2.0 + 0.001),
                          (0.72, 0.62, 0.42, 1.0), 0.02))
    if feat.get("flap_line"):
        for sy in (-1, 1):
            out.append(visual(f"flap_{sy}", (lx - 0.02, 0.003, 0.002),
                              (0, sy * 0.03, hz / 2.0 + 0.001), dk, spec))
        for sx in (-1, 1):
            for sy in (-1, 1):
                out.append(visual(
                    f"carton_edge_{sx}_{sy}", (0.008, 0.008, hz),
                    (sx * (lx / 2.0 - 0.004), sy * (wy / 2.0 - 0.004), 0), acc, spec))

    out.append(plate_visuals(
        "marker", plate_center, label["side"], sku["_pattern"],
        float(label["marker_size_m"]), float(label["plate_margin_m"]),
        frame=bool(label.get("frame", True))))
    return "\n".join(out)


def model_config(name, description):
    return (
        '<?xml version="1.0" ?>\n'
        "<model>\n"
        f"  <name>{name}</name>\n"
        "  <version>1.0</version>\n"
        '  <sdf version="1.9">model.sdf</sdf>\n'
        "  <author><name>W2.54-B2-D</name></author>\n"
        f"  <description>{description}</description>\n"
        "</model>\n"
    )


def write_model(name, sdf_body, description, static):
    d = ROOT / "models" / name
    d.mkdir(parents=True, exist_ok=True)
    (d / "model.config").write_text(model_config(name, description), encoding="utf-8")
    (d / "model.sdf").write_text(
        '<?xml version="1.0" ?>\n'
        '<sdf version="1.9">\n'
        f'  <model name="{name}">\n'
        f"    <static>{'true' if static else 'false'}</static>\n"
        '    <link name="link">\n'
        f"{sdf_body}\n"
        "    </link>\n"
        "  </model>\n"
        "</sdf>\n",
        encoding="utf-8",
    )


def build_box_model(sku, marker_id, model_name, description):
    dims = sku["dimensions_m"]
    lx, wy, hz = float(dims["x"]), float(dims["y"]), float(dims["z"])
    mats = SKU_MATERIALS[sku["material"]]
    body = "\n".join([
        inertial_xml(float(sku["mass_kg"]), (lx, wy, hz)),
        collision("collision", (lx, wy, hz), (0, 0, 0), mats["mu"], mats["mu2"]),
        box_visuals(sku),
    ])
    write_model(model_name, body, description, static=False)


def build_placard(marker_id, pattern, marker_size=0.24, plate_margin=0.02):
    name = f"b2d_placard_empty_{marker_id}"
    visuals = [
        plate_visuals("marker", (0.0, 0.0, 0.0), "-x", pattern, marker_size, plate_margin, frame=True),
        visual("bracket", (0.012, 0.03, 0.12), (0.006, 0.0, -0.06), FRAME_DARK),
        visual("foot", (0.06, 0.06, 0.02), (0.006, 0.0, -0.13), FRAME_DARK),
    ]
    write_model(name, "\n".join(visuals),
                f"empty-slot placard; marker_id={marker_id}; marker_size_m={marker_size}; "
                "state=EMPTY; geometry-built ArUco; static; provenance=DESIGN_PARAMETER", static=True)


def build_shelf():
    name = "b2d_shelf_bay"
    deck_color = (0.55, 0.57, 0.60, 1.0)
    steel = (0.30, 0.32, 0.35, 1.0)
    plinth_color = (0.18, 0.19, 0.20, 1.0)
    lip_color = (0.38, 0.40, 0.43, 1.0)
    parts = []
    # plinth (also the 2D-lidar solid base in the production racks)
    parts.append(visual("plinth", (1.0, 1.2, 0.4), (0, 0, 0.2), plinth_color, 0.1))
    parts.append(collision("plinth_c", (1.0, 1.2, 0.4), (0, 0, 0.2), 0.9, 0.9))
    # posts
    for sx in (-1, 1):
        for sy in (-1, 1):
            parts.append(visual(f"post_{sx}_{sy}", (0.08, 0.08, 2.2),
                                (sx * 0.46, sy * 0.56, 1.1), steel, 0.25))
            parts.append(collision(f"post_{sx}_{sy}_c", (0.08, 0.08, 2.2),
                                   (sx * 0.46, sy * 0.56, 1.1), 0.9, 0.9))
    # decks and beams: beam top is flush with deck top (0.43 / 1.33 / 2.23)
    for i, deck_top in enumerate((0.43, 1.33, 2.23)):
        deck_z = deck_top - 0.015
        beam_z = deck_top - 0.045
        parts.append(visual(f"deck_{i}", (0.96, 1.16, 0.03), (0, 0, deck_z), deck_color, 0.3))
        parts.append(collision(f"deck_{i}_c", (0.96, 1.16, 0.03), (0, 0, deck_z), 0.9, 0.9))
        for sx in (-1, 1):
            parts.append(visual(f"beam_{i}_x{sx}", (0.08, 1.2, 0.09),
                                (sx * 0.46, 0, beam_z), steel, 0.25))
            parts.append(collision(f"beam_{i}_x{sx}_c", (0.08, 1.2, 0.09),
                                   (sx * 0.46, 0, beam_z), 0.9, 0.9))
        for sy in (-1, 1):
            parts.append(visual(f"beam_{i}_y{sy}", (1.0, 0.08, 0.09),
                                (0, sy * 0.56, beam_z), steel, 0.25))
            parts.append(collision(f"beam_{i}_y{sy}_c", (1.0, 0.08, 0.09),
                                   (0, sy * 0.56, beam_z), 0.9, 0.9))
        # rear lip keeps a dynamic box from sliding off the back
        parts.append(visual(f"lip_{i}", (0.02, 1.16, 0.02), (0.48, 0, deck_top + 0.01), lip_color, 0.2))
        parts.append(collision(f"lip_{i}_c", (0.02, 1.16, 0.02), (0.48, 0, deck_top + 0.01), 0.9, 0.9))
    # foot plates
    for sx in (-1, 1):
        for sy in (-1, 1):
            parts.append(visual(f"foot_{sx}_{sy}", (0.12, 0.12, 0.01),
                                (sx * 0.46, sy * 0.56, 0.005), lip_color, 0.2))
    write_model(name, "\n".join(parts),
                "1.2 m single-bay, 3-level shelf; deck tops 0.43/1.33/2.23 m; "
                "clear width 1.04 m; static; matches W2.41 bay geometry", static=True)


def build_pallet():
    name = "b2d_pallet"
    wood = (0.52, 0.40, 0.26, 1.0)
    darkwood = (0.38, 0.28, 0.16, 1.0)
    parts = [
        visual("base_collision", (1.2, 1.0, 0.14), (0, 0, 0.07), wood, 0.05),
        collision("base_collision_c", (1.2, 1.0, 0.14), (0, 0, 0.07), 0.8, 0.8),
    ]
    for sy in (-0.45, 0.0, 0.45):
        parts.append(visual(f"bearer_{sy}", (1.2, 0.10, 0.06), (0, sy, 0.03), darkwood, 0.05))
        parts.append(visual(f"stringer_{sy}", (1.2, 0.08, 0.06), (0, sy, 0.09), wood, 0.05))
    for x in (-0.40, -0.20, 0.0, 0.20, 0.40):
        parts.append(visual(f"board_{x}", (0.15, 1.0, 0.02), (x, 0, 0.13), wood, 0.05))
    write_model(name, "\n".join(parts),
                "1.2 x 1.0 x 0.14 m pallet; deck top 0.14 m; static; collision is the full base", static=True)


def step_pose(layout):
    return list(layout["shelf"]["pose"])


def resolve_layout(layout, catalog, rules):
    sku_by_id = {s["sku_id"]: s for s in catalog["skus"]}
    instances = []
    placards = []
    used = {}
    bin_lo, bin_hi = catalog["marker_policy"]["bin_range"]
    plac_lo, plac_hi = catalog["marker_policy"]["placard_range"]

    def check_marker(mid, kind, owner):
        if kind == "bin":
            lo, hi = bin_lo, bin_hi
        else:
            lo, hi = plac_lo, plac_hi
        if not (lo <= mid <= hi):
            raise SystemExit(f"marker {mid} for {owner} outside {kind} range {lo}-{hi}")
        if mid in used and used[mid] != owner:
            raise SystemExit(f"marker {mid} used by both {used[mid]} and {owner}")
        used[mid] = owner

    def add(iid, sku_id, marker_id, pose, group, placement):
        sku = sku_by_id[sku_id]
        check_marker(int(marker_id), "bin", iid)
        dims = sku["dimensions_m"]
        instances.append({
            "instance_id": iid,
            "model_name": f"b2d_inst_{slug(iid)}",
            "sku": sku_id,
            "marker_id": int(marker_id),
            "group": group,
            "placement": placement,
            "pose": [round(float(v), 6) for v in pose],
            "dims": {k: float(dims[k]) for k in ("x", "y", "z")},
            "color": sku["color"],
            "mass_kg": float(sku["mass_kg"]),
            "max_stack": int(sku["stacking"]["max_stack"]),
            "marker_size_m": float(sku["label"]["marker_size_m"]),
        })

    # lineup: one instance per SKU, markers 10-19, floor
    lineup = layout["lineup"]
    for idx, item in enumerate(lineup["items"]):
        sku = sku_by_id[item["sku"]]
        h = float(sku["dimensions_m"]["z"])
        x = float(lineup["x"])
        y = float(lineup["y_start"]) + idx * float(lineup["spacing"])
        z = float(lineup["z_base"]) + h / 2.0 + 0.001
        add(item.get("id", f"lineup_{idx:02d}"), item["sku"], item["marker_id"],
            [x, y, z, 0, 0, float(lineup.get("yaw", 0.0))], "lineup",
            {"kind": "floor", "index": idx, "y": y})

    # shelf
    sp = step_pose(layout)
    for level_block in layout["shelf"]["levels"]:
        level = int(level_block["level"])
        deck_top = float(rules["shelf"]["levels"][level]["deck_top_z_m"])
        for item in level_block["items"]:
            if "placard_marker_id" in item:
                mid = int(item["placard_marker_id"])
                check_marker(mid, "placard", item["id"])
                mpose = rules["shelf"]["empty_slot"]["marker_center_pose"]
                placards.append({
                    "slot_id": item["id"],
                    "marker_id": mid,
                    "model_name": f"b2d_placard_empty_{mid}",
                    "pose": [round(sp[0] + mpose[0], 6),
                             round(sp[1] + float(item["pos_y"]), 6),
                             round(sp[2] + mpose[2], 6), 0, 0, 0],
                    "level": level,
                    "pos_y": float(item["pos_y"]),
                })
                continue
            skus = item.get("stack") or [item["sku"]]
            markers = item.get("marker_ids") or [item["marker_id"]]
            if len(skus) != len(markers):
                raise SystemExit(f"{item['id']}: stack and marker_ids length mismatch")
            z_cursor = deck_top
            for layer, (sku_id, mid) in enumerate(zip(skus, markers)):
                sku = sku_by_id[sku_id]
                dims = sku["dimensions_m"]
                iid = item["id"] if len(skus) == 1 else f"{item['id']}_{layer + 1}"
                x = sp[0] - 0.5 + float(rules["shelf"]["front_setback_m"]) + float(dims["x"]) / 2.0
                y = sp[1] + float(item["pos_y"])
                z = sp[2] + z_cursor + float(dims["z"]) / 2.0 + 0.001
                add(iid, sku_id, mid, [x, y, z, 0, 0, sp[5]], "shelf", {
                    "kind": "shelf", "level": level, "pos_y": float(item["pos_y"]),
                    "layer": layer, "deck_top_z": deck_top,
                    "x_formula": "shelf_front + setback + depth/2",
                })
                z_cursor += float(dims["z"])

    # pallet
    pp = layout["pallet"]["pose"]
    pallet_top = float(rules["pallet"]["deck_top_z_m"])
    for item in layout["pallet"]["items"]:
        sku = sku_by_id[item["sku"]]
        dims = sku["dimensions_m"]
        x = pp[0] + float(item["offset"][0])
        y = pp[1] + float(item["offset"][1])
        z = pp[2] + pallet_top + float(dims["z"]) / 2.0 + 0.001
        add(item["id"], item["sku"], item["marker_id"], [x, y, z, 0, 0, pp[5]], "pallet", {
            "kind": "pallet", "offset": item["offset"], "layer": 0,
            "deck_top_z": pallet_top,
        })

    # free-floor stack demos
    for group in layout.get("stack_demo", []):
        gp = group["pose"]
        z_cursor = float(gp[2]) if len(gp) > 2 else 0.0
        for layer, item in enumerate(group["items"]):
            sku = sku_by_id[item["sku"]]
            dims = sku["dimensions_m"]
            z = z_cursor + float(dims["z"]) / 2.0 + 0.001
            add(f"{group['id']}_{layer + 1}", item["sku"], item["marker_id"],
                [gp[0], gp[1], z, 0, 0, 0], "stack_demo", {
                    "kind": "stack", "group": group["id"], "layer": layer,
                })
            z_cursor += float(dims["z"])
    return instances, placards


def world_xml(instances, placards, layout, rules):
    sp = layout["shelf"]["pose"]
    pp = layout["pallet"]["pose"]
    lines = [
        '<?xml version="1.0" ?>',
        '<sdf version="1.9">',
        '  <world name="b2d_asset_gallery">',
        '    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>',
        '    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>',
        '    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">',
        '      <render_engine>ogre2</render_engine>',
        '    </plugin>',
        '    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>',
        '    <physics name="3ms" type="ode">',
        '      <max_step_size>0.003</max_step_size>',
        '      <real_time_factor>1</real_time_factor>',
        '    </physics>',
        '    <scene>',
        '      <ambient>0.68 0.68 0.68 1</ambient>',
        '      <background>0.86 0.88 0.90 1</background>',
        '      <shadows>false</shadows>',
        '    </scene>',
        '    <light type="directional" name="sun">',
        '      <cast_shadows>false</cast_shadows>',
        '      <pose>0 0 10 0 0 0</pose>',
        '      <diffuse>0.80 0.80 0.80 1</diffuse>',
        '      <specular>0.10 0.10 0.10 1</specular>',
        '      <direction>-0.3 0.4 -0.9</direction>',
        '    </light>',
        '    <light type="directional" name="fill">',
        '      <cast_shadows>false</cast_shadows>',
        '      <pose>0 0 8 0 0 0</pose>',
        '      <diffuse>0.25 0.25 0.25 1</diffuse>',
        '      <specular>0.05 0.05 0.05 1</specular>',
        '      <direction>0.4 -0.3 -0.8</direction>',
        '    </light>',
        '    <model name="floor">',
        '      <static>true</static>',
        '      <pose>0 0 -0.05 0 0 0</pose>',
        '      <link name="link">',
        '        <collision name="c"><geometry><box><size>16 14 0.1</size></box></geometry></collision>',
        '        <visual name="v"><geometry><box><size>16 14 0.1</size></box></geometry>',
        '          <material><ambient>0.55 0.57 0.58 1</ambient><diffuse>0.55 0.57 0.58 1</diffuse></material>',
        '        </visual>',
        '      </link>',
        '    </model>',
        '    <model name="back_wall">',
        '      <static>true</static>',
        '      <pose>2.0 0 1.6 0 0 0</pose>',
        '      <link name="link">',
        '        <collision name="c"><geometry><box><size>0.1 14 3.2</size></box></geometry></collision>',
        '        <visual name="v"><geometry><box><size>0.1 14 3.2</size></box></geometry>',
        '          <material><ambient>0.62 0.64 0.66 1</ambient><diffuse>0.62 0.64 0.66 1</diffuse></material>',
        '        </visual>',
        '      </link>',
        '    </model>',
    ]
    # cameras
    for name, pose, topic, hfov, width, height in (
        ("b2d_camera_overview", (-7.5, 0.0, 2.4, 0.0, -0.15, 0.0),
         "/b2d/gallery/overview", 1.2, 1280, 720),
        ("b2d_camera_shelf", (-3.0, 0.0, 1.5, 0.0, 0.0, 0.0),
         "/b2d/gallery/shelf", 1.3, 960, 540),
    ):
        lines += [
            f'    <model name="{name}">',
            '      <static>true</static>',
            f'      <pose>{vec(pose)}</pose>',
            '      <link name="link">',
            '        <sensor name="camera" type="camera">',
            '          <always_on>true</always_on>',
            '          <visualize>false</visualize>',
            f'          <topic>{topic}</topic>',
            '          <camera>',
            f'            <horizontal_fov>{f(hfov)}</horizontal_fov>',
            f'            <image><width>{width}</width><height>{height}</height><format>R8G8B8</format></image>',
            '            <clip><near>0.1</near><far>60</far></clip>',
            '          </camera>',
            '        </sensor>',
            '      </link>',
            '    </model>',
        ]
    lines += [
        '    <!-- ===================== B2-D asset library ===================== -->',
        '    <include>',
        '      <uri>model://b2d_shelf_bay</uri>',
        '      <name>b2d_shelf_bay</name>',
        f'      <pose>{vec(sp)}</pose>',
        '    </include>',
        '    <include>',
        '      <uri>model://b2d_pallet</uri>',
        '      <name>b2d_pallet</name>',
        f'      <pose>{vec(pp)}</pose>',
        '    </include>',
    ]
    for p in placards:
        lines += [
            '    <include>',
            f'      <uri>model://{p["model_name"]}</uri>',
            f'      <name>{p["slot_id"]}</name>',
            f'      <pose>{vec(p["pose"])}</pose>',
            '    </include>',
        ]
    for inst in instances:
        lines += [
            '    <include>',
            f'      <uri>model://{inst["model_name"]}</uri>',
            f'      <name>{inst["instance_id"]}</name>',
            f'      <pose>{vec(inst["pose"])}</pose>',
            '    </include>',
        ]
    lines += ['  </world>', '</sdf>', '']
    return "\n".join(lines)


def recommended_range(marker_size):
    return 782.83 * marker_size / 45.0


def build_reports(catalog, instances, placards):
    rows = []
    for s in catalog["skus"]:
        dims = s["dimensions_m"]
        ms = float(s["label"]["marker_size_m"])
        rows.append({
            "sku": s["sku_id"],
            "name_zh": s["name_zh"],
            "style": s["style"],
            "material": s["material"],
            "dims_x": dims["x"], "dims_y": dims["y"], "dims_z": dims["z"],
            "color": s["color"]["name"],
            "rgb": s["color"]["rgba"][:3],
            "mass_kg": s["mass_kg"],
            "max_stack": s["stacking"]["max_stack"],
            "marker_id": s["label"]["marker_id"],
            "marker_size_m": ms,
            "plate_size_m": round(ms + 2.0 * float(s["label"]["plate_margin_m"]), 6),
            "recommended_max_range_m": round(recommended_range(ms), 3),
            "model": s["model"],
            "legacy_w250_bin": (s.get("legacy") or {}).get("w250_bin_id"),
        })

    manifest = {
        "schema": "w254.b2d.build_summary.v1",
        "generated_by": "artifacts/w2_54_b2_d_assets/tools/build_assets.py",
        "counts": {
            "skus": len(catalog["skus"]),
            "templates": len(catalog["skus"]),
            "box_instances": len(instances),
            "placards": len(placards),
            "shelf_models": 1,
            "pallet_models": 1,
            "gallery_worlds": 1,
        },
        "marker_ids": {
            "bins": sorted(i["marker_id"] for i in instances),
            "placards": sorted(p["marker_id"] for p in placards),
        },
        "sku_table": rows,
        "instances": instances,
        "placards": placards,
    }
    (ROOT / "reports").mkdir(exist_ok=True)
    (ROOT / "reports" / "build_summary.json").write_text(
        json.dumps(manifest, indent=1, ensure_ascii=False), encoding="utf-8")
    (ROOT / "reports" / "gallery_instances.json").write_text(
        json.dumps({"instances": instances, "placards": placards}, indent=1, ensure_ascii=False),
        encoding="utf-8")
    with open(ROOT / "reports" / "sku_table.csv", "w", newline="", encoding="utf-8") as fh:
        w = csv.writer(fh)
        w.writerow(["sku", "name_zh", "style", "material", "dims_x", "dims_y", "dims_z",
                    "color", "r", "g", "b", "mass_kg", "max_stack", "marker_id",
                    "marker_size_m", "plate_size_m", "recommended_max_range_m", "model",
                    "legacy_w250_bin"])
        for r in rows:
            w.writerow([r["sku"], r["name_zh"], r["style"], r["material"],
                        r["dims_x"], r["dims_y"], r["dims_z"], r["color"],
                        *r["rgb"], r["mass_kg"], r["max_stack"], r["marker_id"],
                        r["marker_size_m"], r["plate_size_m"],
                        r["recommended_max_range_m"], r["model"], r["legacy_w250_bin"]])
    return manifest


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--catalog", default=str(ROOT / "config" / "sku_catalog.yaml"))
    ap.add_argument("--layout", default=str(ROOT / "config" / "gallery_layout.yaml"))
    ap.add_argument("--rules", default=str(ROOT / "config" / "placement_rules.yaml"))
    ap.add_argument("--patterns", default=str(ROOT / "config" / "aruco_patterns.json"))
    args = ap.parse_args()

    catalog = load_yaml(args.catalog)
    layout = load_yaml(args.layout)
    rules = load_yaml(args.rules)
    patterns = json.loads(Path(args.patterns).read_text(encoding="utf-8"))["ids"]

    global SKU_MATERIALS
    SKU_MATERIALS = catalog["materials"]

    for sku in catalog["skus"]:
        mid = int(sku["label"]["marker_id"])
        sku["_pattern"] = patterns[str(mid)]
        build_box_model(
            sku, mid, Path(sku["model"]).name,
            f"SKU={sku['sku_id']}; marker_id={mid}; "
            f"dims={sku['dimensions_m']['x']}x{sku['dimensions_m']['y']}x{sku['dimensions_m']['z']}; "
            f"material={sku['material']}; provenance=DESIGN_PARAMETER")

    for mid in range(4):
        build_placard(mid, patterns[str(mid)])

    build_shelf()
    build_pallet()

    instances, placards = resolve_layout(layout, catalog, rules)
    for inst in instances:
        sku = next(s for s in catalog["skus"] if s["sku_id"] == inst["sku"])
        sku["_pattern"] = patterns[str(inst["marker_id"])]
        build_box_model(
            sku, inst["marker_id"], inst["model_name"],
            f"instance={inst['instance_id']}; group={inst['group']}; "
            f"SKU={inst['sku']}; marker_id={inst['marker_id']}; "
            f"dims={inst['dims']['x']}x{inst['dims']['y']}x{inst['dims']['z']}; "
            f"provenance=DESIGN_PARAMETER")

    world = world_xml(instances, placards, layout, rules)
    (ROOT / "worlds").mkdir(exist_ok=True)
    (ROOT / "worlds" / "b2d_asset_gallery.sdf").write_text(world, encoding="utf-8")

    manifest = build_reports(catalog, instances, placards)
    print(f"templates={len(catalog['skus'])} instances={len(instances)} "
          f"placards={len(placards)} world={ROOT / 'worlds' / 'b2d_asset_gallery.sdf'}")
    print(f"marker bins={manifest['marker_ids']['bins']}")
    print(f"marker placards={manifest['marker_ids']['placards']}")


if __name__ == "__main__":
    main()

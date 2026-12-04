#!/usr/bin/env python3
"""Independent static validation of the W2.54-B2-D asset library.

This does not launch Gazebo. It checks:
  * catalog and marker registry consistency
  * generated SDF geometry, inertia, marker patterns and absence of textures
  * resolved gallery layout against placement_rules.yaml
  * world includes resolve to model directories and carry the expected poses
  * colour separation and vision-profile consistency
  * no reference to production / W2.50 assets

Run: python tools/validate_assets.py
Exit code: 0 = PASS, 1 = FAIL. Warnings do not fail the run.
"""
import argparse
import colorsys
import json
import math
import re
import xml.etree.ElementTree as ET
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parents[1]
TOL = 1e-5
TEXTURE_TAGS = {
    "albedo_map", "normal_map", "roughness_map", "metalness_map",
    "emissive_map", "diffuse_map", "specular_map", "ambient_map",
    "metalness_map", "roughness_map",
}
PRODUCTION_TOKENS = ("indoor_patrol", "vision_pipeline", "warehouse_catalog", "w241_", "w250_", "w2_42a")


class V:
    def __init__(self):
        self.checks = []
        self.errors = []
        self.warnings = []

    def check(self, ok, cid, detail):
        self.checks.append({"id": cid, "status": "PASS" if ok else "FAIL", "detail": detail})
        if not ok:
            self.errors.append(f"{cid}: {detail}")
        return ok

    def warn(self, cid, detail):
        self.warnings.append({"id": cid, "detail": detail})

    def summary(self):
        return {
            "schema": "w254.b2d.validation.v1",
            "status": "PASS" if not self.errors else "FAIL",
            "checks": self.checks,
            "warnings": self.warnings,
            "errors": self.errors,
        }


def load_yaml(path):
    with open(path, encoding="utf-8") as fh:
        return yaml.safe_load(fh)


def floats(text):
    return [float(x) for x in text.split()]


def size_of(visual):
    node = visual.find("geometry/box/size")
    return floats(node.text) if node is not None else None


def visual_by_name(root, name):
    for v in root.iter("visual"):
        if v.get("name") == name:
            return v
    return None


def collision_by_name(root, name):
    for c in root.iter("collision"):
        if c.get("name") == name:
            return c
    return None


def marker_modules(root):
    got = set()
    for v in root.iter("visual"):
        name = v.get("name", "")
        m = re.fullmatch(r"marker_m([0-5])([0-5])", name)
        if m:
            got.add((int(m.group(1)), int(m.group(2))))
    return got


def expected_modules(pattern):
    return {(r, c) for r in range(6) for c in range(6) if pattern[r][c]}


def parse_model(model_name):
    d = ROOT / "models" / model_name
    sdf = d / "model.sdf"
    cfg = d / "model.config"
    return d, sdf, cfg


def hsv(rgb):
    h, s, v = colorsys.rgb_to_hsv(*rgb)
    return round(h * 179.0, 2), round(s * 255.0, 2), round(v * 255.0, 2)


def bounds(inst):
    p = inst["pose"]
    d = inst["dims"]
    return (p[0] - d["x"] / 2.0, p[0] + d["x"] / 2.0,
            p[1] - d["y"] / 2.0, p[1] + d["y"] / 2.0,
            p[2] - d["z"] / 2.0, p[2] + d["z"] / 2.0)


def overlap_1d(a0, a1, b0, b1):
    return min(a1, b1) - max(a0, b0)


def check_catalog(v, catalog, patterns):
    skus = catalog["skus"]
    ids = [s["sku_id"] for s in skus]
    v.check(len(ids) == len(set(ids)), "catalog.unique_sku", f"{len(ids)} SKUs, {len(set(ids))} unique")
    marker_ids = [int(s["label"]["marker_id"]) for s in skus]
    v.check(len(marker_ids) == len(set(marker_ids)), "catalog.unique_template_marker",
            f"template marker IDs={marker_ids}")
    lo, hi = catalog["marker_policy"]["bin_range"]
    v.check(all(lo <= m <= hi for m in marker_ids), "catalog.marker_range",
            f"all template markers in {lo}-{hi}")
    for s in skus:
        d = s["dimensions_m"]
        v.check(min(float(d[k]) for k in ("x", "y", "z")) > 0, "catalog.dims_positive", s["sku_id"])
        v.check(float(s["mass_kg"]) > 0, "catalog.mass_positive", s["sku_id"])
        v.check(int(s["stacking"]["max_stack"]) >= 1, "catalog.stack_positive", s["sku_id"])
        ms = float(s["label"]["marker_size_m"])
        pm = float(s["label"]["plate_margin_m"])
        plate = ms + 2 * pm
        v.check(plate <= float(d["z"]) - 0.015 and plate <= float(d["y"]) - 0.015,
                "catalog.plate_fits", f"{s['sku_id']} plate={plate:.3f} dims={d}")
        v.check(s["label"]["side"] in ("-x", "+x", "-y", "+y"), "catalog.label_side", s["sku_id"])
        v.check(str(s["label"]["marker_id"]) in patterns, "catalog.pattern_present",
                f"{s['sku_id']} marker={s['label']['marker_id']}")


def check_model_common(v, name, sku, marker_id, patterns, static_expected=False):
    d, sdf_path, cfg_path = parse_model(name)
    v.check(sdf_path.exists(), "model.sdf_exists", name)
    v.check(cfg_path.exists(), "model.config_exists", name)
    if not (sdf_path.exists() and cfg_path.exists()):
        return None, None
    root = ET.parse(sdf_path).getroot()
    cfg = ET.parse(cfg_path).getroot()
    model = root.find("model")
    v.check(model is not None and model.get("name") == name, "model.name", name)
    v.check(cfg.findtext("name") == name, "model.config_name", name)
    static = model.findtext("static", "false").strip() == "true"
    v.check(static == static_expected, "model.static", f"{name} static={static} expected={static_expected}")

    if sku is not None:
        body = visual_by_name(root, "body")
        v.check(body is not None, "model.body_present", name)
        if body is not None:
            dims = [float(sku["dimensions_m"][k]) for k in ("x", "y", "z")]
            got = size_of(body)
            v.check(got is not None and all(abs(a - b) < 1e-9 for a, b in zip(got, dims)),
                    "model.body_dims", f"{name} got={got} expected={dims}")

    if sku is not None:
        coll = collision_by_name(root, "collision")
        v.check(coll is not None, "model.collision_present", name)
        if coll is not None:
            got = size_of(coll)
            dims = [float(sku["dimensions_m"][k]) for k in ("x", "y", "z")]
            v.check(got is not None and all(abs(a - b) < 1e-9 for a, b in zip(got, dims)),
                    "model.collision_dims", f"{name} got={got}")
        mass = root.find(".//inertial/mass")
        v.check(mass is not None and abs(float(mass.text) - float(sku["mass_kg"])) < 1e-9,
                "model.inertial_mass", f"{name} mass={mass.text if mass is not None else None}")
        for tag in ("ixx", "iyy", "izz"):
            node = root.find(f".//inertial/inertia/{tag}")
            v.check(node is not None and float(node.text) > 0, "model.inertia_positive", f"{name} {tag}")

    if marker_id is not None:
        got = marker_modules(root)
        want = expected_modules(patterns[str(marker_id)])
        v.check(got == want, "model.marker_pattern",
                f"{name} marker={marker_id} got={len(got)} want={len(want)}")

    plate = visual_by_name(root, "marker_base")
    v.check(plate is not None, "model.plate_present", name)
    if plate is not None and sku is not None:
        side = sku["label"]["side"]
        ms = float(sku["label"]["marker_size_m"])
        pm = float(sku["label"]["plate_margin_m"])
        plate_size = ms + 2 * pm
        got = size_of(plate)
        if side in ("-x", "+x"):
            want = [0.006, plate_size, plate_size]
        else:
            want = [plate_size, 0.006, plate_size]
        v.check(got is not None and all(abs(a - b) < 1e-6 for a, b in zip(got, want)),
                "model.plate_size", f"{name} got={got} want={want}")

    # no texture maps anywhere in the model
    tags = {el.tag for el in root.iter()}
    v.check(not (tags & TEXTURE_TAGS), "model.no_textures", f"{name} tags={sorted(tags & TEXTURE_TAGS)}")
    desc = cfg.findtext("description", "")
    v.check("DESIGN_PARAMETER" in desc, "model.provenance", name)
    return root, cfg


def check_layout(v, catalog, rules, instances, placards):
    by_sku = {s["sku_id"]: s for s in catalog["skus"]}
    shelf_rules = rules["shelf"]
    shelf_pose = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
    # shelf boxes
    for level_block in shelf_rules["levels"]:
        level = int(level_block["index"])
        deck = float(level_block["deck_top_z_m"])
        items = [i for i in instances if i["group"] == "shelf" and i["placement"]["level"] == level]
        v.check(len(items) > 0, "layout.shelf_level_nonempty", f"level {level}")
        # A vertical stack is one lateral column; check each column separately.
        columns = {}
        for inst in items:
            key = round(float(inst["placement"]["pos_y"]), 6)
            columns.setdefault(key, []).append(inst)
        intervals = []
        for key, col in sorted(columns.items()):
            col.sort(key=lambda i: i["placement"]["layer"])
            prev_top = None
            for inst in col:
                x0, x1, y0, y1, z0, z1 = bounds(inst)
                v.check(x0 >= -0.48 - TOL, "layout.shelf_front_setback",
                        f"{inst['instance_id']} x0={x0:.4f}")
                v.check(x1 <= 0.42 + TOL, "layout.shelf_rear_clearance",
                        f"{inst['instance_id']} x1={x1:.4f}")
                v.check(y0 >= -0.52 - TOL and y1 <= 0.52 + TOL, "layout.shelf_width",
                        f"{inst['instance_id']} y=[{y0:.4f},{y1:.4f}]")
                if prev_top is None:
                    v.check(abs(z0 - (deck + 0.001)) < 1e-4, "layout.shelf_stack_base",
                            f"{inst['instance_id']} z0={z0:.4f} deck={deck}")
                else:
                    v.check(abs(z0 - prev_top) < 1e-4, "layout.shelf_stack_contact",
                            f"{inst['instance_id']} z0={z0:.4f} prev_top={prev_top:.4f}")
                prev_top = z1
            v.check(prev_top - deck <= 0.78 + 1e-4, "layout.shelf_stack_height",
                    f"level {level} column {key:.2f} height={prev_top - deck:.4f}")
            width = max(i["dims"]["y"] for i in col)
            intervals.append((key - width / 2.0, key + width / 2.0, col[0]["instance_id"]))
        for p in placards:
            if p["level"] == level:
                intervals.append((p["pos_y"] - 0.146, p["pos_y"] + 0.146, p["slot_id"]))
        intervals.sort()
        for a, b in zip(intervals, intervals[1:]):
            gap = b[0] - a[1]
            v.check(gap >= 0.05 - TOL, "layout.shelf_lateral_gap",
                    f"level {level} {a[2]}..{b[2]} gap={gap:.4f}")
        # label side and observation band
        for inst in items:
            sku = by_sku[inst["sku"]]
            v.check(sku["label"]["side"] == "-x", "layout.shelf_label_side", inst["instance_id"])
            label_front = inst["pose"][0] - inst["dims"]["x"] / 2.0 - 0.011
            v.check(label_front >= -0.50 - TOL, "layout.shelf_label_no_overhang",
                    f"{inst['instance_id']} label_front={label_front:.4f}")
            if level == 0:
                v.check(0.40 <= inst["pose"][2] <= 1.10, "layout.shelf_label_band",
                        f"{inst['instance_id']} z={inst['pose'][2]:.3f}")
            else:
                v.warn("layout.display_only_level",
                       f"{inst['instance_id']} level {level} is display-only; not in observation band")

    # pallet
    pallet_items = [i for i in instances if i["group"] == "pallet"]
    v.check(len(pallet_items) == 4, "layout.pallet_count", f"count={len(pallet_items)}")
    intervals = []
    if pallet_items:
        first = pallet_items[0]
        base_x = first["pose"][0] - float(first["placement"]["offset"][0])
        base_y = first["pose"][1] - float(first["placement"]["offset"][1])
        base_z = first["pose"][2] - (0.14 + first["dims"]["z"] / 2.0 + 0.001)
    for inst in pallet_items:
        x0, x1, y0, y1, z0, z1 = bounds(inst)
        v.check(x0 - base_x >= -0.55 - TOL and x1 - base_x <= 0.55 + TOL, "layout.pallet_x",
                f"{inst['instance_id']} x=[{x0 - base_x:.3f},{x1 - base_x:.3f}]")
        v.check(y0 - base_y >= -0.45 - TOL and y1 - base_y <= 0.45 + TOL, "layout.pallet_y",
                f"{inst['instance_id']} y=[{y0 - base_y:.3f},{y1 - base_y:.3f}]")
        v.check(abs(z0 - (base_z + 0.141)) < 1e-4, "layout.pallet_z",
                f"{inst['instance_id']} z0={z0:.4f} base={base_z:.4f}")
        v.check(z1 - (base_z + 0.14) <= 1.0 + 1e-4, "layout.pallet_height",
                f"{inst['instance_id']} h={z1 - (base_z + 0.14):.3f}")
        intervals.append((x0 - base_x, x1 - base_x, y0 - base_y, y1 - base_y, inst["instance_id"]))
    for i in range(len(intervals)):
        for j in range(i + 1, len(intervals)):
            a, b = intervals[i], intervals[j]
            ov = overlap_1d(a[0], a[1], b[0], b[1])
            oy = overlap_1d(a[2], a[3], b[2], b[3])
            gap = max(-ov, -oy)
            v.check(gap >= 0.04 - TOL, "layout.pallet_gap",
                    f"{a[4]}..{b[4]} gap={gap:.4f}")

    # floor stacks
    for group_id in sorted({i["placement"].get("group") for i in instances
                            if i["group"] == "stack_demo"}):
        items = sorted([i for i in instances if i["group"] == "stack_demo"
                        and i["placement"].get("group") == group_id],
                       key=lambda i: i["placement"]["layer"])
        v.check(len(items) >= 1, "layout.stack_nonempty", group_id)
        v.check(len({i["sku"] for i in items}) == 1, "layout.stack_same_sku", group_id)
        sku = by_sku[items[0]["sku"]]
        v.check(len(items) <= int(sku["stacking"]["max_stack"]), "layout.stack_max",
                f"{group_id} count={len(items)} max={sku['stacking']['max_stack']}")
        prev_top = None
        for inst in items:
            x0, x1, y0, y1, z0, z1 = bounds(inst)
            if prev_top is None:
                v.check(abs(z0 - 0.001) < 1e-4, "layout.stack_base", f"{inst['instance_id']} z0={z0:.4f}")
            else:
                v.check(abs(z0 - prev_top) < 1e-4, "layout.stack_contact",
                        f"{inst['instance_id']} z0={z0:.4f} prev={prev_top:.4f}")
            v.check(abs(inst["pose"][0] - items[0]["pose"][0]) < 0.01, "layout.stack_align_x", inst["instance_id"])
            v.check(abs(inst["pose"][1] - items[0]["pose"][1]) < 0.01, "layout.stack_align_y", inst["instance_id"])
            prev_top = z1

    # lineup spacing and floor-group separation
    lineup = sorted([i for i in instances if i["group"] == "lineup"], key=lambda i: i["pose"][1])
    for a, b in zip(lineup, lineup[1:]):
        gap = (b["pose"][1] - b["dims"]["y"] / 2.0) - (a["pose"][1] + a["dims"]["y"] / 2.0)
        v.check(gap >= 0.05 - TOL, "layout.lineup_gap",
                f"{a['instance_id']}..{b['instance_id']} gap={gap:.4f}")
    floor = [i for i in instances if i["group"] in ("lineup", "stack_demo", "pallet")]
    for i in range(len(floor)):
        for j in range(i + 1, len(floor)):
            a, b = bounds(floor[i]), bounds(floor[j])
            ox = overlap_1d(a[0], a[1], b[0], b[1])
            oy = overlap_1d(a[2], a[3], b[2], b[3])
            oz = overlap_1d(a[4], a[5], b[4], b[5])
            if ox > TOL and oy > TOL and oz > TOL:
                v.check(False, "layout.floor_overlap",
                        f"{floor[i]['instance_id']} overlaps {floor[j]['instance_id']}")


def check_markers(v, catalog, instances, placards):
    bins = [i["marker_id"] for i in instances]
    v.check(len(bins) == len(set(bins)), "markers.unique_bins", f"{len(bins)} instances")
    lo, hi = catalog["marker_policy"]["bin_range"]
    v.check(all(lo <= m <= hi for m in bins), "markers.bin_range", f"{lo}-{hi}")
    plac = [p["marker_id"] for p in placards]
    plo, phi = catalog["marker_policy"]["placard_range"]
    v.check(all(plo <= m <= phi for m in plac), "markers.placard_range", f"{plo}-{phi}")
    v.check(not (set(bins) & set(plac)), "markers.no_bin_placard_overlap", f"bins={sorted(set(bins) & set(plac))}")
    template = {int(s["label"]["marker_id"]): s["sku_id"] for s in catalog["skus"]}
    for inst in instances:
        if inst["marker_id"] in template:
            v.check(template[inst["marker_id"]] == inst["sku"],
                    "markers.template_identity", f"{inst['marker_id']} -> {inst['sku']}")


def check_world(v, instances, placards, layout, catalog):
    world_path = ROOT / "worlds" / "b2d_asset_gallery.sdf"
    v.check(world_path.exists(), "world.exists", str(world_path))
    if not world_path.exists():
        return
    root = ET.parse(world_path).getroot()
    world = root.find("world")
    v.check(world is not None and world.get("name") == layout["world_name"], "world.name",
            world.get("name") if world is not None else None)
    includes = []
    for inc in world.iter("include"):
        uri = inc.findtext("uri")
        name = inc.findtext("name")
        pose = floats(inc.findtext("pose"))
        includes.append((uri, name, pose))
    names = [x[1] for x in includes]
    v.check(len(names) == len(set(names)), "world.unique_include_names", f"{len(names)} includes")
    expected = {}
    expected["b2d_shelf_bay"] = (f"model://b2d_shelf_bay", layout["shelf"]["pose"])
    expected["b2d_pallet"] = (f"model://b2d_pallet", layout["pallet"]["pose"])
    for p in placards:
        expected[p["slot_id"]] = (f"model://{p['model_name']}", p["pose"])
    for inst in instances:
        expected[inst["instance_id"]] = (f"model://{inst['model_name']}", inst["pose"])
    got = {name: (uri, pose) for uri, name, pose in includes}
    v.check(set(got) == set(expected), "world.include_set",
            f"missing={sorted(set(expected) - set(got))} extra={sorted(set(got) - set(expected))}")
    for name, (uri, pose) in expected.items():
        if name not in got:
            continue
        guri, gpose = got[name]
        v.check(guri == uri, "world.include_uri", f"{name} got={guri} want={uri}")
        v.check(len(gpose) == 6 and all(abs(a - b) < 1e-4 for a, b in zip(gpose, pose)),
                "world.include_pose", f"{name} got={gpose} want={pose}")
        model_name = uri.replace("model://", "")
        v.check((ROOT / "models" / model_name / "model.sdf").exists(),
                "world.uri_resolves", f"{uri}")
    text = world_path.read_text(encoding="utf-8")
    v.check(not any(tok in text for tok in PRODUCTION_TOKENS), "world.no_production_refs",
            f"tokens={[t for t in PRODUCTION_TOKENS if t in text]}")
    v.check(world.find(".//sensor[@type='camera']") is not None, "world.camera_present", "camera sensor")
    v.check("GZ_SIM_RESOURCE_PATH" not in text, "world.no_env_inside_file", "resource path is external")
    # every dynamic box include must resolve to a static=false model
    for inst in instances:
        model = ET.parse(ROOT / "models" / inst["model_name"] / "model.sdf").getroot().find("model")
        v.check(model.findtext("static").strip() == "false", "world.dynamic_box",
                inst["instance_id"])


def check_vision(v, catalog):
    vp_path = ROOT / "config" / "vision_profile.yaml"
    vp = load_yaml(vp_path)
    entries = {e["sku"]: e for e in vp["hsv_reference"]["entries"]}
    for s in catalog["skus"]:
        if s["sku_id"] not in entries:
            v.check(False, "vision.entry_missing", s["sku_id"])
            continue
        h, sat, val = hsv(s["color"]["rgba"][:3])
        e = entries[s["sku_id"]]
        v.check(abs(h - e["h"]) < 0.3 and abs(sat - e["s"]) < 0.3 and abs(val - e["v"]) < 0.3,
                "vision.hsv_consistency",
                f"{s['sku_id']} got=({h},{sat},{val}) cfg=({e['h']},{e['s']},{e['v']})")
    v.check(vp["dictionary"] == catalog["dictionary"], "vision.dictionary", vp["dictionary"])
    # recommended range table consistency
    fx = float(vp["camera_reference"]["fx_px"])
    for m in vp["markers"]:
        want = round(fx * float(m["size_m"]) / 45.0, 2)
        v.check(abs(want - float(m["recommended_max_range_m"])) < 0.02,
                "vision.range_consistency", f"size={m['size_m']} got={m['recommended_max_range_m']} want={want}")
    # colour separation warnings
    chrom = []
    for s in catalog["skus"]:
        h, sat, val = hsv(s["color"]["rgba"][:3])
        if sat >= 60 and val >= 35 and s["color"]["name"] not in ("grey", "black"):
            chrom.append((s["sku_id"], h))
    for i in range(len(chrom)):
        for j in range(i + 1, len(chrom)):
            d = abs(chrom[i][1] - chrom[j][1])
            d = min(d, 180 - d)
            if d < 20:
                v.warn("vision.close_hue",
                        f"{chrom[i][0]} vs {chrom[j][0]} dH={d:.1f}; use S/V and marker")


def check_w250_compat(v, catalog):
    path = ROOT / "config" / "w250_compat.yaml"
    compat = load_yaml(path)
    bins = compat["bin_map"]
    v.check(len(bins) == 5, "compat.bin_count", f"{len(bins)}")
    skus = {s["sku_id"]: s for s in catalog["skus"]}
    for rec in bins:
        v.check(rec["b2d_sku"] in skus, "compat.sku_exists", rec["b2d_sku"])
        v.check(int(rec["marker_id"]) == int(skus[rec["b2d_sku"]]["label"]["marker_id"]),
                "compat.marker_match", rec["w250_bin_id"])
        v.check((ROOT / "models" / Path(rec["b2d_model"]).name / "model.sdf").exists(),
                "compat.model_exists", rec["b2d_model"])
        v.check(rec["w250_pose"][2] == 0.58, "compat.w250_pose_z", rec["w250_bin_id"])


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default=str(ROOT / "reports" / "asset_validation.json"))
    args = ap.parse_args()

    catalog = load_yaml(ROOT / "config" / "sku_catalog.yaml")
    rules = load_yaml(ROOT / "config" / "placement_rules.yaml")
    layout = load_yaml(ROOT / "config" / "gallery_layout.yaml")
    patterns = json.loads((ROOT / "config" / "aruco_patterns.json").read_text(encoding="utf-8"))["ids"]
    resolved = json.loads((ROOT / "reports" / "gallery_instances.json").read_text(encoding="utf-8"))
    instances = resolved["instances"]
    placards = resolved["placards"]

    v = V()
    check_catalog(v, catalog, patterns)
    check_markers(v, catalog, instances, placards)

    for sku in catalog["skus"]:
        name = Path(sku["model"]).name
        check_model_common(v, name, sku, int(sku["label"]["marker_id"]), patterns, static_expected=False)

    by_sku = {s["sku_id"]: s for s in catalog["skus"]}
    for inst in instances:
        check_model_common(v, inst["model_name"], by_sku[inst["sku"]],
                           int(inst["marker_id"]), patterns, static_expected=False)
    for p in placards:
        name = p["model_name"]
        check_model_common(v, name, None, int(p["marker_id"]), patterns, static_expected=True)

    # shelf / pallet structure checks
    shelf_root = ET.parse(ROOT / "models" / "b2d_shelf_bay" / "model.sdf").getroot()
    for i, deck_top in enumerate((0.43, 1.33, 2.23)):
        deck = visual_by_name(shelf_root, f"deck_{i}")
        v.check(deck is not None, "shelf.deck_present", f"deck_{i}")
        if deck is not None:
            z = floats(deck.findtext("pose"))[2]
            sz = size_of(deck)[2]
            v.check(abs(z + sz / 2 - deck_top) < 1e-6, "shelf.deck_top",
                    f"deck_{i} top={z + sz / 2:.3f} want={deck_top}")
    pallet_root = ET.parse(ROOT / "models" / "b2d_pallet" / "model.sdf").getroot()
    base = collision_by_name(pallet_root, "base_collision_c")
    v.check(base is not None, "pallet.collision", "base_collision_c")
    if base is not None:
        z = floats(base.findtext("pose"))[2]
        sz = size_of(base)[2]
        v.check(abs(z + sz / 2 - 0.14) < 1e-6, "pallet.deck_top", f"top={z + sz / 2:.3f}")

    check_layout(v, catalog, rules, instances, placards)
    check_world(v, instances, placards, layout, catalog)
    check_vision(v, catalog)
    check_w250_compat(v, catalog)

    # no texture tags / no production references anywhere in generated SDF
    bad_tex = []
    bad_prod = []
    for p in list((ROOT / "models").rglob("*.sdf")) + list((ROOT / "worlds").rglob("*.sdf")):
        text = p.read_text(encoding="utf-8")
        tags = {el.tag for el in ET.parse(p).getroot().iter()}
        if tags & TEXTURE_TAGS:
            bad_tex.append(str(p))
        if any(tok in text for tok in PRODUCTION_TOKENS):
            bad_prod.append(str(p))
    v.check(not bad_tex, "sdf.no_textures", f"{len(bad_tex)} files")
    v.check(not bad_prod, "sdf.no_production_refs", f"{len(bad_prod)} files")

    result = v.summary()
    result["counts"] = {
        "skus": len(catalog["skus"]),
        "templates": len(catalog["skus"]),
        "instances": len(instances),
        "placards": len(placards),
        "model_dirs": len([d for d in (ROOT / "models").iterdir() if d.is_dir()]),
    }
    out = Path(args.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps(result, indent=1, ensure_ascii=False), encoding="utf-8")
    print(f"status={result['status']} checks={len(result['checks'])} "
          f"warnings={len(result['warnings'])} errors={len(result['errors'])}")
    for e in result["errors"][:20]:
        print("ERROR", e)
    for w in result["warnings"][:20]:
        print("WARN", w["id"], w["detail"])
    return 0 if result["status"] == "PASS" else 1


if __name__ == "__main__":
    raise SystemExit(main())

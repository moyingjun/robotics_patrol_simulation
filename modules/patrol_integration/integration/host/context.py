"""Live map context for the C4 workbench front-end (S2-B visual contract).

Adapted from the read-only C1 adapter
(modules/standby_probes/src/live_server.py) so the S2-B page can be
reused unchanged for its map, rack, slot and station layers.  Only read-only
derivations live here; nothing in this module starts ROS or commands motion.
"""
import hashlib
import json
import math
from pathlib import Path

HERE = Path(__file__).resolve().parent
ARTIFACTS = HERE.parents[2]
SCENE_FILE = ARTIFACTS / "inventory_mapping/config/scene_resolved.json"
SKU_FILE = ARTIFACTS / "inventory_mapping/design/sku_catalog.yaml"
ROUTE_FILE = ARTIFACTS / "inventory_mapping/routes/w257_patrol_slam.json"

SCHEMA_CONTEXT = "w26715.s2.c4.context.1"


def read_json(path):
    return json.loads(Path(path).read_text(encoding="utf-8"))


def load_scene():
    return read_json(SCENE_FILE)


def load_route():
    return read_json(ROUTE_FILE)


def load_sku_catalog():
    import yaml
    document = yaml.safe_load(SKU_FILE.read_text(encoding="utf-8"))
    return {str(item["sku_id"]): str(item.get("display_name") or item["sku_id"])
            for item in document.get("skus", [])
            if isinstance(item, dict) and item.get("sku_id")}


def occupancy_digest(map_document):
    cells = map_document.get("cells")
    if not isinstance(cells, list) or not cells:
        raise ValueError("live map has no occupancy cells")
    if any(value not in (-1, 0, 100) for value in cells):
        raise ValueError("live map occupancy is outside {-1, 0, 100}")
    origin = map_document["origin"]
    header = ("w266-occupancy-v1"
              f"|frame_id={map_document['frame']}"
              f"|width={int(map_document['width'])}"
              f"|height={int(map_document['height'])}"
              f"|resolution={float(map_document['resolution']):.9f}"
              f"|origin_x={float(origin[0]):.9f}"
              f"|origin_y={float(origin[1]):.9f}"
              f"|origin_yaw={float(origin[2]):.9f}"
              f"|count={len(cells)}")
    payload = bytes(value & 0xFF for value in cells)
    return "sha256:" + hashlib.sha256(header.encode("utf-8") + b"\n" + payload).hexdigest()


def mm(value):
    return int(round(float(value) * 1000.0))


def urad(value):
    return int(round(float(value) * 1_000_000.0))


def rack_footprint(center_xy, yaw, width, depth):
    cx, cy = float(center_xy[0]), float(center_xy[1])
    cosine, sine = math.cos(yaw), math.sin(yaw)
    xs, ys = [], []
    for sx in (-0.5, 0.5):
        for sy in (-0.5, 0.5):
            lx, ly = sx * float(width), sy * float(depth)
            xs.append(cx + lx * cosine - ly * sine)
            ys.append(cy + lx * sine + ly * cosine)
    return {"x_min_mm": mm(min(xs)), "x_max_mm": mm(max(xs)),
            "y_min_mm": mm(min(ys)), "y_max_mm": mm(max(ys))}


class Catalog:
    """Read-only projection of the frozen SCN-A scene onto the live map."""

    def __init__(self):
        self.scene = load_scene()
        self.route = load_route()
        self.sku_names = load_sku_catalog()
        self.categories = read_json(ARTIFACTS / "warehouse_scenarios/catalog.json")["racks"]
        self.datum = [float(self.scene["map_offset"]["x"]), float(self.scene["map_offset"]["y"])]
        self.slot_scene = {slot["slot_id"]: slot for slot in self.scene["slots"]}
        self.slot_bin = {item["slot_id"]: item for item in self.scene["bins"]}
        self.slot_placard = {item["slot_id"]: item for item in self.scene["placards"]}
        self.stations = []
        for index, pose in enumerate(self.scene["observation_poses"]):
            category = self.categories[pose["rack_id"]]
            label = category["rack_id"]
            x_m = pose["pose_m"][0] + self.datum[0]
            y_m = pose["pose_m"][1] + self.datum[1]
            self.stations.append({
                "id": f"view:{pose['pose_id']}",
                "internal_id": pose["pose_id"],
                "label": label,
                "name": f"{pose['rack_id']} · {category['category']}",
                "rack_id": pose["rack_id"],
                "display_order": index + 1,
                "pose": {"x_mm": mm(x_m), "y_mm": mm(y_m), "yaw_urad": urad(pose["yaw_rad"])},
                "pose_m": [x_m, y_m, float(pose["yaw_rad"])],
                "slot_ids": list(pose["slots"]),
            })

    def station_for_slot(self, slot_id):
        for station in self.stations:
            if slot_id in station["slot_ids"]:
                return station["id"]
        return ""

    def slot_meta(self, slot_id):
        record = self.slot_scene.get(slot_id, {})
        level = str(record.get("level") or slot_id.split("-")[1])
        column = str(record.get("column") or slot_id.split("-")[2])
        bin_record = self.slot_bin.get(slot_id)
        if bin_record:
            sku_id = str(bin_record.get("sku_id") or "")
            sku_name = self.sku_names.get(sku_id, "未登记 SKU")
            object_id = bin_record.get("object_id")
            marker_id = bin_record.get("marker_id")
        else:
            sku_id, sku_name, object_id, marker_id = "", "空位（无货箱）", None, None
        placard = self.slot_placard.get(slot_id) or {}
        return {"level": level, "column": column,
                "z_mm": mm(record.get("reference_pose_world_m", [0, 0, 0.64])[2]),
                "yaw_urad": urad(record.get("rack_yaw_rad", 0.0)),
                "display_offset_y_mm": -130 if level == "L1" else 130,
                "sku_id": sku_id, "sku_name": sku_name, "object_id": object_id,
                "marker_id": marker_id, "placard_marker_id": placard.get("marker_id")}

    def home_pose(self):
        home = self.route.get("home") or {"map": [0.0, 0.0], "yaw": 0.0}
        return {"x_mm": mm(home["map"][0]), "y_mm": mm(home["map"][1]),
                "yaw_urad": urad(home.get("yaw", 0.0)),
                "pose_m": [float(home["map"][0]), float(home["map"][1]), float(home.get("yaw", 0.0))]}

    def build_context(self, map_document, digest):
        datum = map_document.get("datum") or [self.datum[0], self.datum[1], 0.0]
        racks = []
        footprints = {}
        for rack in map_document.get("racks", []):
            footprint = rack_footprint(rack["map"], rack["yaw"], rack["width"], rack["depth"])
            footprints[rack["id"]] = footprint
            category = self.categories[rack["id"]]
            racks.append({"rack_id": rack["id"], "label": f"{category['rack_id']}（{rack['id']}）",
                          "category_w268": category, "footprint": footprint,
                          "center": {"x_mm": mm(rack["map"][0]), "y_mm": mm(rack["map"][1])},
                          "levels": ["L1", "L2"], "columns": ["C1", "C2"]})
        slots = []
        for slot in map_document.get("slots", []):
            meta = self.slot_meta(slot["id"])
            slots.append({
                "slot_id": slot["id"], "rack_id": slot["rack"],
                "level": meta["level"], "column": meta["column"],
                "station_id": self.station_for_slot(slot["id"]),
                "pose": {"x_mm": mm(slot["map"][0]), "y_mm": mm(slot["map"][1]),
                         "z_mm": meta["z_mm"], "yaw_urad": meta["yaw_urad"]},
                "display_offset_y_mm": meta["display_offset_y_mm"],
                "sku_id": meta["sku_id"], "sku_name": meta["sku_name"],
                "rack_footprint": footprints.get(slot["rack"]),
            })
        return {
            "schema": SCHEMA_CONTEXT,
            "evidence_level": "LIVE",
            "run_id": map_document.get("run_id", ""),
            "map_digest": digest,
            "map": {
                "frame_id": map_document["frame"],
                "map_digest": digest,
                "width": int(map_document["width"]),
                "height": int(map_document["height"]),
                "resolution_mm": mm(map_document["resolution"]),
                "origin_x_mm": mm(map_document["origin"][0]),
                "origin_y_mm": mm(map_document["origin"][1]),
                "occupancy": [int(value) for value in map_document["cells"]],
            },
            "home": {key: self.home_pose()[key] for key in ("x_mm", "y_mm", "yaw_urad")},
            "example_polygon": [
                {"x_mm": 450, "y_mm": -2150}, {"x_mm": 4750, "y_mm": -2150},
                {"x_mm": 4750, "y_mm": 2150}, {"x_mm": 450, "y_mm": 2150},
            ],
            "racks": racks,
            "slots": slots,
            "stations": [dict(row) for row in self.stations],
            "ui": {"source": "LIVE /map via Phase A operator service",
                   "map_version": map_document.get("version"),
                   "map_datum_m": datum,
                   "note": "racks/slots/stations follow the S2-B visual contract as UI extensions.",
                   "map_offset_m": self.datum},
        }

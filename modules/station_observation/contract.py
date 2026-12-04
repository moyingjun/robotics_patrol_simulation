"""Validate the four C2 goals against W2.60's frozen route and rack geometry."""
import json
from math import atan2, dist, pi, remainder
from pathlib import Path
import sys

ART = Path(__file__).resolve().parent.parent
W257 = ART / "inventory_mapping"
W260 = ART / "mission_manager"
C2 = ART / "navigation_operator"
sys.path.insert(0, str(C2 / "host"))
from driver_c2 import LEGS

ROUTE = W257 / "routes/w257_patrol_slam.json"
SCENE = W257 / "config/scene_resolved.json"


def load_route():
    route = json.loads(ROUTE.read_text(encoding="utf-8"))
    world_route = json.loads((W257 / "routes/w257_patrol_world.json").read_text(encoding="utf-8"))
    scene = json.loads(SCENE.read_text(encoding="utf-8"))
    slots = {row["slot_id"]: row["rack_id"] for row in scene["slots"]}
    racks = {row["rack_id"]: row["pose_world_m"] for row in scene["racks"]}
    offset = [route["map_offset"][axis] for axis in ("x", "y")]
    mapping = []
    for _, c2_name, x, y, yaw in LEGS:
        candidates = route["stations"] if c2_name != "HOME" else [route["home"]]
        hits = [row for row in candidates if dist(row["map"], [x, y]) < 0.001
                and abs(remainder(row["yaw"] - yaw, 2 * pi)) < 0.001]
        if len(hits) != 1:
            raise ValueError(f"C2 goal {c2_name} does not uniquely match the frozen route")
        row = hits[0]
        world_rows = world_route["stations"] if c2_name != "HOME" else [world_route["home"]]
        source, = (item for item in world_rows if item["name"] == row["name"])
        if source["world"] != row["world"] or source["yaw"] != row["yaw"]:
            raise ValueError(f"Frozen world/map routes disagree at {row['name']}")
        if dist([value + delta for value, delta in zip(row["world"], offset)], row["map"]) > 0.001:
            raise ValueError(f"World-to-map mismatch at {row['name']}")
        if c2_name != "HOME":
            rack_id = row["target"]
            sx, sy = row["world"]
            rx, ry, _ = racks[rack_id]
            heading = atan2(ry - sy, rx - sx)
            if abs(remainder(yaw - heading, 2 * pi)) > 0.001 or rack_id != c2_name:
                raise ValueError(f"Goal {c2_name} does not face {rack_id}")
            if len(row["slots"]) != 4 or set(row["slots"]) != {sid for sid, rack in slots.items() if rack == rack_id}:
                raise ValueError(f"Slot ownership mismatch at {rack_id}")
        mapping.append({"c2": c2_name, "station": row["name"], "map": row["map"],
                        "world": row["world"], "yaw": row["yaw"], "slots": row.get("slots", [])})
    if [row["station"] for row in mapping[:-1]] != [row["name"] for row in route["stations"]]:
        raise ValueError("Frozen station order does not match C2")
    if len(slots) != 16 or len(scene["bins"]) != 10:
        raise ValueError("Frozen scene does not match C3's production dimensions")
    route["_source"] = str(ROUTE)
    return route, mapping, scene

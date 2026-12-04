"""Prepare physical stock edits without changing the expected catalog."""
from copy import deepcopy
import json
import math
from pathlib import Path
import xml.etree.ElementTree as ET

HERE = Path(__file__).resolve().parent
# 前端用预期档案列出货品，下面的场景清单提供实体名和摆放位姿。
EXPECTED = json.loads((HERE / "catalog.json").read_text(encoding="utf-8"))
MANIFEST = json.loads((HERE.parent / "inventory_mapping/config/scene_manifest_scn_a.json").read_text(encoding="utf-8"))
SLOTS = {r["slot_id"]: r for group in ("bins", "placards") for r in MANIFEST[group]}
BINS = {r["object_id"]: r for r in MANIFEST["bins"]}


def validate_edit(edit):
    if (not isinstance(edit, dict) or set(edit) != {"slot", "identity"}
            or not isinstance(edit["slot"], str) or edit["slot"] not in SLOTS
            or (edit["identity"] is not None and
                (not isinstance(edit["identity"], str) or edit["identity"] not in BINS))):
        raise ValueError("请选择有效货位和货箱")
    return dict(edit)


def catalog():
    return {"slots": sorted(SLOTS), "bins": EXPECTED["bins"]}


def prepare_stock(derived, edit):
    edit = validate_edit(edit)
    # 每轮从标准 World 生成独立场景。编辑后的摆放只写入本轮目录，核验仍使用原台账。
    tree = ET.parse(HERE / "world/qr.sdf")
    world = tree.find("world")
    includes = {el.findtext("name"): el for el in world.findall("include")}
    dest = SLOTS[edit["slot"]]
    source = BINS.get(edit["identity"])
    moved_from = None
    if source is None or source["slot_id"] != edit["slot"]:
        old = includes[dest["entity"]]
        if source is not None or "object_id" in dest:
            world.remove(old)
        if source:
            original = includes[source["entity"]]
            # 移动已有货箱时先移除原实体，避免同一个 ArUco 身份在场景中出现两次。
            world.remove(original)
            moved = deepcopy(original)
            depth, _, height = source["size_m"]
            x, y, z = dest["pose_world_m"]
            yaw = dest["yaw_rad"]
            original_depth, _, original_height = dest.get("size_m", [0, 0, .30])
            delta = depth / 2 - original_depth / 2 + (0 if "object_id" in dest else .055)
            dz = (height - original_height) / 2
            # At +/- pi/2 the box depth points along world Y, opposite the camera.
            moved.find("pose").text = " ".join(map(str, (
                x + delta * math.cos(yaw), y + delta * math.sin(yaw), z + dz, 0, 0, yaw)))
            world.append(moved)
            moved_from = source["slot_id"]
    # 原货位移走后，仍需看到空位标牌才能确认空置。变更记录供换轮后追溯。
    target = derived / "stock-layout.sdf"
    tree.write(target, encoding="utf-8", xml_declaration=True)
    (derived / "round_scene.json").write_text(json.dumps({
        "scene": "stock", "edit": edit, "vacated_slot": moved_from,
        "empty_requires_placard": True}, ensure_ascii=False, indent=2), encoding="utf-8")
    return target


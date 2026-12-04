"""Read single-marker identity and box-body colors from inspection photos."""
from collections import Counter, defaultdict
import json
from pathlib import Path

import cv2
import numpy as np

CATALOG = json.loads(Path(__file__).with_name("catalog.json").read_text(encoding="utf-8"))
SCENE = Path(__file__).resolve().parents[1] / "inventory_mapping/config/scene_manifest_scn_a.json"
MARKERS = {row["marker_id"]: row for row in json.loads(SCENE.read_text(encoding="utf-8"))["bins"]}
RANGES = {"blue": (101, 131), "green": (35, 86), "yellow": (22, 35), "purple": (131, 158)}
LABELS = {
    "QR_UNREADABLE": "二维码未读出", "UNKNOWN_IDENTITY": "未知货物身份",
    "DUPLICATE_QR": "重复二维码", "QR_ARUCO_CONFLICT": "二维码与 ArUco 身份不符",
    "WRONG_RACK": "放错货架", "WRONG_SLOT": "货位与档案不符",
    "WRONG_COLOR": "箱体颜色不符", "MARKER_UNREADABLE": "货箱标记未确认",
    "DUPLICATE_MARKER": "同一货箱标记出现于多个货位", "MARKER_CONFLICT": "货位内出现不同货箱标记", "COLOR_UNCERTAIN": "颜色待确认",
    "QR_AMBIGUOUS": "二维码读数不一致",
}


def category_color(crop):
    if crop.size < 60:
        return None, 0.0
    h, s, v = cv2.cvtColor(crop, cv2.COLOR_BGR2HSV).reshape(-1, 3).T
    # 按整个采样区计算各色比例。低饱和或过暗像素不投票，背景占比过大时也难以达到 70%。
    votes = {name: float(((h >= low) & (h < high) & (s >= 65) & (v >= 40)).mean())
             for name, (low, high) in RANGES.items()}
    best = max(votes, key=votes.get)
    return (best if votes[best] >= .70 else None), round(votes[best], 3)


def crop_at(image, cx, cy, dx, dy):
    height, width = image.shape[:2]
    xmin, xmax = max(0, round(cx-dx)), min(width, round(cx+dx))
    ymin, ymax = max(0, round(cy-dy)), min(height, round(cy+dy))
    return image[ymin:ymax, xmin:xmax]


def box_color(image, x, y, scale, width=.55, marker_size=.24):
    # 用码和箱体的尺寸在码两侧定位采样区，尽量避开黑白码板以及箱体外的货架。
    inner = (marker_size + .112) / 2
    outer = width / 2
    center = (inner + outer) / 2
    half_width = (outer - inner) * .24
    samples = [category_color(crop_at(image, x + sign*center*scale, y,
                                      half_width*scale, .043*scale)) for sign in (-1, 1)]
    # 单侧有可靠颜色时可用。两侧都未达阈值或结论冲突时留待复核。
    known = {color for color, _ in samples if color}
    if len(known) != 1:
        return None, 0.0
    return max((sample for sample in samples if sample[0]), key=lambda sample: sample[1])


def annotate_frames(frames, raw, directory):
    """Use camera pixels and same-image ArUco geometry to locate label crops."""
    if not frames or not raw:
        return
    indices = sorted(set(np.linspace(0, len(raw)-1, min(6, len(raw)), dtype=int)))
    for index in indices:
        item = raw[index]
        # 把存档照片配到时间最接近的识别帧，避免用错另一张图上的码位置。
        frame = min(frames, key=lambda row: abs(row["sim_stamp"] - item["image_stamp_sim"]))
        if abs(frame["sim_stamp"] - item["image_stamp_sim"]) > .12 or "labels_w268" in frame:
            continue
        image = cv2.imread(str(directory / item["file"]))
        if image is None:
            continue
        result = []
        for marker in frame["markers"]:
            if marker.get("kind") != "bin" or not marker.get("observed_slot"):
                continue
            x, y = marker["center_px"]
            side = marker["side_px"]
            if side < 23:
                continue
            known = MARKERS.get(marker["marker_id"])
            if not known:
                continue
            scale = side / known["marker_size_m"]
            color, score = box_color(image, x, y, scale, known["size_m"][1], known["marker_size_m"])
            result.append({"slot_id": marker["observed_slot"], "identity": known["object_id"],
                           "marker_id": marker["marker_id"], "color": color,
                           "color_confidence": score, "photo": item["file"]})
        frame["labels_w268"] = result


def verify(inventory, windows):
    sightings = defaultdict(list)
    for frames in windows.values():
        for frame in frames:
            for row in frame.get("labels_w268", []):
                sightings[row["slot_id"]].append(row)
    # Old saved windows still carry QR observations and remain readable.
    legacy = any("qr" in row for rows in sightings.values() for row in rows)

    def identities(row):
        return row.get("qr", []) if legacy else ([row["identity"]] if row.get("identity") else [])

    by_identity = defaultdict(set)
    for slot, rows in sightings.items():
        for row in rows:
            for code in identities(row):
                if code in CATALOG["bins"]:
                    by_identity[code].add(slot)
    anomalies = []
    for slot in inventory["slots"]:
        slot_id = slot["slot_id"]
        physical = slot_id.split("-")[0]
        rack = CATALOG["racks"][physical]
        slot["rack_w268"] = rack
        if slot["state"] != "OCCUPIED" and not any(identities(row) for row in sightings[slot_id]):
            continue
        rows = sightings[slot_id]
        codes = Counter(code for row in rows for code in identities(row))
        code = codes.most_common(1)[0][0] if codes else (None if legacy else slot.get("object_id"))
        counts = Counter(row["color"] for row in rows if row["color"])
        # 多帧的有效颜色结论需要一致。只要出现冲突，就保留颜色待确认。
        color = counts.most_common(1)[0][0] if counts and len(counts) == 1 else None
        score = max((r["color_confidence"] for r in rows if r["color"] == color and color), default=0.0)
        info = CATALOG["bins"].get(code)
        flags = []
        if not code:
            flags.append("QR_UNREADABLE" if legacy else "MARKER_UNREADABLE")
        elif not info:
            flags.append("UNKNOWN_IDENTITY")
        if len(codes) > 1:
            flags.append("QR_AMBIGUOUS" if legacy else "MARKER_CONFLICT")
        if code and slot.get("object_id") and slot["object_id"] != code:
            flags.append("QR_ARUCO_CONFLICT" if legacy else "MARKER_CONFLICT")
        details = None
        if info:
            expected = CATALOG["racks"][info["home"].split("-")[0]]
            details = {**info, "category": expected["category"], "rack_id": expected["rack_id"],
                       "expected_color": expected["color"], "expected_label": expected["label"],
                       "received_at": CATALOG["received_at"], "current_slot": slot_id}
            if len(by_identity[code]) > 1:
                flags.append("DUPLICATE_QR" if legacy else "DUPLICATE_MARKER")
            # 货位和颜色是两项独立核验，同色货箱放错格也会被记录。
            if rack["rack_id"] != expected["rack_id"]:
                flags.append("WRONG_RACK")
            elif slot_id != info["home"]:
                flags.append("WRONG_SLOT")
            if color and color != expected["color"]:
                flags.append("WRONG_COLOR")
        if not color:
            flags.append("COLOR_UNCERTAIN")
        slot["verification_w268"] = {"state": "REVIEW" if flags else "MATCHED",
                                     "qr_id": code if legacy else None, "identity": code,
                                     "identity_source": "QR" if legacy else "ARUCO",
                                     "color": color, "color_confidence": score,
                                     "details": details, "flags": flags}
        anomalies.extend({"slot_id": slot_id, "type": flag, "label": LABELS[flag]}
                         for flag in flags)
    inventory["verification_anomalies"] = anomalies
    return inventory

"""Read QR and category patches from synchronized inspection photos."""
from collections import Counter, defaultdict
import json
from pathlib import Path

import cv2
import numpy as np

CATALOG = json.loads(Path(__file__).with_name("catalog.json").read_text(encoding="utf-8"))
SCENE = Path(__file__).resolve().parents[1] / "w2_57/config/scene_manifest_scn_a.json"
MARKER_SIZE = {row["marker_id"]: row["marker_size_m"]
               for row in json.loads(SCENE.read_text(encoding="utf-8"))["bins"]}
RANGES = {"blue": (101, 131), "green": (35, 86), "yellow": (22, 35), "purple": (131, 158)}
LABELS = {
    "QR_UNREADABLE": "二维码未读出", "UNKNOWN_IDENTITY": "未知货物身份",
    "DUPLICATE_QR": "重复二维码", "QR_ARUCO_CONFLICT": "二维码与 ArUco 身份不符",
    "WRONG_RACK": "放错货架", "WRONG_SLOT": "货位与档案不符",
    "WRONG_COLOR": "色标不符", "COLOR_UNCERTAIN": "颜色待确认",
    "QR_AMBIGUOUS": "二维码读数不一致",
}


def category_color(crop):
    if crop.size < 60:
        return None, 0.0
    h, s, v = cv2.cvtColor(crop, cv2.COLOR_BGR2HSV).reshape(-1, 3).T
    votes = {name: float(((h >= low) & (h < high) & (s >= 65) & (v >= 40)).mean())
             for name, (low, high) in RANGES.items()}
    best = max(votes, key=votes.get)
    return (best if votes[best] >= .70 else None), round(votes[best], 3)


def crop_at(image, cx, cy, dx, dy):
    height, width = image.shape[:2]
    xmin, xmax = max(0, round(cx-dx)), min(width, round(cx+dx))
    ymin, ymax = max(0, round(cy-dy)), min(height, round(cy+dy))
    return image[ymin:ymax, xmin:xmax]


def decode_roi(detector, crop):
    if min(crop.shape[:2]) < 20:
        return None
    gray = cv2.cvtColor(crop, cv2.COLOR_BGR2GRAY)
    up = cv2.resize(gray, None, fx=3, fy=3, interpolation=cv2.INTER_CUBIC)
    for view in (up, 255-up):
        try:
            data, _, _ = detector.detectAndDecode(view)
        except cv2.error:
            continue
        if data:
            return data.strip()[:96]
    return None


def annotate_frames(frames, raw, directory):
    """Use camera pixels and same-image ArUco geometry to locate label crops."""
    if not frames or not raw:
        return
    detector = cv2.QRCodeDetector()
    indices = sorted(set(np.linspace(0, len(raw)-1, min(6, len(raw)), dtype=int)))
    for index in indices:
        item = raw[index]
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
            scale = side / MARKER_SIZE.get(marker["marker_id"], .24)
            qrs = {decode_roi(detector, crop_at(image, x + sign*.317*scale, y, .18*scale, .173*scale))
                   for sign in (-1, 1)}
            qrs.discard(None)
            color, score = max((category_color(crop_at(image, x + sign*.232*scale, y, .028*scale, .043*scale))
                                for sign in (-1, 1)), key=lambda row: row[1])
            result.append({"slot_id": marker["observed_slot"], "qr": sorted(qrs),
                           "color": color, "color_confidence": score, "photo": item["file"]})
        frame["labels_w268"] = result


def verify(inventory, windows):
    sightings = defaultdict(list)
    for frames in windows.values():
        for frame in frames:
            for row in frame.get("labels_w268", []):
                sightings[row["slot_id"]].append(row)
    by_identity = defaultdict(set)
    for slot, rows in sightings.items():
        for row in rows:
            for code in row["qr"]:
                if code in CATALOG["bins"]:
                    by_identity[code].add(slot)
    anomalies = []
    for slot in inventory["slots"]:
        slot_id = slot["slot_id"]
        physical = slot_id.split("-")[0]
        rack = CATALOG["racks"][physical]
        slot["rack_w268"] = rack
        if slot["state"] != "OCCUPIED" and not any(row["qr"] for row in sightings[slot_id]):
            continue
        rows = sightings[slot_id]
        codes = Counter(code for row in rows for code in row["qr"])
        code = codes.most_common(1)[0][0] if codes else None
        counts = Counter(row["color"] for row in rows if row["color"])
        color = counts.most_common(1)[0][0] if counts and len(counts) == 1 else None
        score = max((r["color_confidence"] for r in rows if r["color"] == color and color), default=0.0)
        info = CATALOG["bins"].get(code)
        flags = []
        if not code:
            flags.append("QR_UNREADABLE")
        elif not info:
            flags.append("UNKNOWN_IDENTITY")
        if len(codes) > 1:
            flags.append("QR_AMBIGUOUS")
        if code and slot.get("object_id") and slot["object_id"] != code:
            flags.append("QR_ARUCO_CONFLICT")
        details = None
        if info:
            expected = CATALOG["racks"][info["home"].split("-")[0]]
            details = {**info, "category": expected["category"], "rack_id": expected["rack_id"],
                       "expected_color": expected["color"], "expected_label": expected["label"],
                       "received_at": CATALOG["received_at"], "current_slot": slot_id}
            if len(by_identity[code]) > 1:
                flags.append("DUPLICATE_QR")
            if rack["rack_id"] != expected["rack_id"]:
                flags.append("WRONG_RACK")
            elif slot_id != info["home"]:
                flags.append("WRONG_SLOT")
            if color and color != expected["color"]:
                flags.append("WRONG_COLOR")
        if not color:
            flags.append("COLOR_UNCERTAIN")
        slot["verification_w268"] = {"state": "REVIEW" if flags else "MATCHED",
                                     "qr_id": code, "color": color, "color_confidence": score,
                                     "details": details, "flags": flags}
        anomalies.extend({"slot_id": slot_id, "type": flag, "label": LABELS[flag]}
                         for flag in flags)
    inventory["verification_anomalies"] = anomalies
    return inventory

"""Read-only slot observation snapshot builder for W2.67-18.

Public entry points:
    build_snapshot(run_dir, task_id, slot_ids) -> dict
    resolve_photo(snapshot, run_dir, run_id, slot_id, capture_id) -> Path | None

Only the selected task is read.  Nothing is written.  Photo resolution is
restricted to a basename already present in the validated snapshot and to a
regular, non-symlink JPEG inside the task's ``patrol/raw`` directory.
"""

from __future__ import annotations

import hashlib
import json
import math
import os
import re
from pathlib import Path
from urllib.parse import urlencode

import cv2
import numpy as np

SCHEMA = "w26718.slot_observations.v1"
PHOTO_ROUTE = "/api/w2/slot-observations/photo"
_COLOR_NAMES = frozenset(
    "red orange yellow green cyan blue purple pink white gray black brown".split()
)
_CAPTURE_RE = re.compile(r"^[0-9a-f]{64}$")
_JPEG_MAGIC = b"\xff\xd8\xff"
_LOW_QUALITY = frozenset(
    {"LOW_QUALITY", "LOW", "BLURRY", "BAD", "DEGRADED", "UNUSABLE", "FAILED"}
)
_REJECTED_QUALITY = frozenset({"FAILED", "UNUSABLE"})


# ---------------------------------------------------------------------------
# small validation helpers
# ---------------------------------------------------------------------------


def _finite_number(value):
    return (
        isinstance(value, (int, float))
        and not isinstance(value, bool)
        and math.isfinite(float(value))
    )


def _valid_timestamp(value):
    if not _finite_number(value):
        return None
    value = float(value)
    if value < 0.0:
        return None
    return value


def _valid_task_id(value):
    return isinstance(value, str) and re.fullmatch(r"[a-f0-9]{32}", value) is not None


def _read_json(path):
    try:
        if not _regular_non_symlink(path):
            return None
        with open(path, "r", encoding="utf-8") as fh:
            return json.load(fh)
    except (OSError, ValueError, UnicodeError):
        return None


def _slot_id_of(value):
    if isinstance(value, str) and value:
        return value
    if isinstance(value, dict):
        for key in ("slot_id", "id", "slot"):
            candidate = value.get(key)
            if isinstance(candidate, str) and candidate:
                return candidate
    return None


def _target_slots(window):
    target = window.get("target_slots")
    if isinstance(target, dict):
        raw = list(target.keys())
    elif isinstance(target, (list, tuple, set)):
        raw = list(target)
    else:
        raw = []
    out = set()
    for item in raw:
        slot = _slot_id_of(item)
        if slot:
            out.add(slot)
    return out


def _normalize_marker_id(value):
    if isinstance(value, bool):
        return None
    if isinstance(value, int):
        return value
    if isinstance(value, str) and value.strip().lstrip("-").isdigit():
        return int(value)
    return None


def _normalize_object_id(value):
    return value if isinstance(value, str) and value else None


def _bbox(value, width=None, height=None, integers=True):
    if not isinstance(value, (list, tuple)) or len(value) != 4:
        return None
    parts = []
    for item in value:
        if not _finite_number(item):
            return None
        if integers and not isinstance(item, int):
            return None
        parts.append(int(item) if integers else float(item))
    x1, y1, x2, y2 = parts
    if not (x1 < x2 and y1 < y2):
        return None
    if width is not None and height is not None:
        if x1 < 0 or y1 < 0 or x2 > width or y2 > height:
            return None
    return tuple(parts)


def _resolve_base(run_dir, task_id):
    return run_dir / "tasks" / task_id


def _load_inventory(base):
    for candidate in (base / "inventory.json",):
        data = _read_json(candidate)
        if isinstance(data, dict):
            return data
    return None


def _ledger(inventory):
    """Map slot_id -> {status, object_id, marker_id} from the old ledger."""
    result = {}
    raw = inventory.get("slots") if isinstance(inventory, dict) else None
    entries = []
    if isinstance(raw, dict):
        entries = [(key, value) for key, value in raw.items()]
    elif isinstance(raw, list):
        entries = [(_slot_id_of(item), item) for item in raw]
    for key, item in entries:
        slot = key if isinstance(key, str) and key else _slot_id_of(item)
        if not slot:
            continue
        status = None
        object_id = None
        marker_id = None
        if isinstance(item, str):
            status = item.strip().upper() or None
        elif isinstance(item, dict):
            status = item.get("status", item.get("state"))
            status = status.strip().upper() if isinstance(status, str) else None
            if status is None and isinstance(item.get("occupied"), bool):
                status = "OCCUPIED" if item["occupied"] else "EMPTY"
            recognition = item.get("recognition")
            recognition = recognition if isinstance(recognition, dict) else {}
            object_id = _normalize_object_id(
                item.get("object_id", recognition.get("object_id"))
            )
            marker_id = _normalize_marker_id(
                item.get("marker_id", recognition.get("marker_id"))
            )
        if status in ("PRESENT", "FULL"):
            status = "OCCUPIED"
        elif status in ("VACANT", "FREE"):
            status = "EMPTY"
        if status not in ("OCCUPIED", "EMPTY"):
            status = None
        result[slot] = {
            "status": status,
            "object_id": object_id,
            "marker_id": marker_id,
        }
    return result


def _anomaly_reason(inventory, slot):
    raw = inventory.get("anomalies") if isinstance(inventory, dict) else None
    entries = []
    if isinstance(raw, dict):
        entries = [(key, value) for key, value in raw.items()]
    elif isinstance(raw, list):
        entries = [(None, value) for value in raw]
    for key, item in entries:
        item_slot = key if isinstance(key, str) else None
        reason = None
        if isinstance(item, str):
            reason = item
        elif isinstance(item, dict):
            item_slot = item.get("observed_slot") or _slot_id_of(item) or item.get("plan_slot") or item_slot
            reason = item.get("reason") or item.get("type") or item.get("code") or item.get("kind")
            status = item.get("status")
            if isinstance(status, str) and status.strip().upper() in ("RESOLVED", "OK", "NONE"):
                continue
        else:
            reason = "ANOMALY" if item else None
        if item_slot == slot and reason:
            if isinstance(reason, str):
                normalized = re.sub(r"[^A-Za-z0-9]+", "_", reason).strip("_").upper()
                if normalized in {"OCCLUDED", "CONTRADICTORY_MARKERS", "MULTIPLE_OBJECTS",
                                  "WRONG_SLOT_PLACARD", "WRONG_LOCATION", "UNEXPECTED_ITEM",
                                  "OCCUPANCY_MISMATCH", "MISSING_ITEM", "MISMATCHED_BIN_LABEL"}:
                    return normalized
    return None


def _degraded(task_id, slot_ids, run_id=None):
    return {
        "schema": SCHEMA,
        "run_id": run_id if isinstance(run_id, str) and run_id else None,
        "task_id": task_id if isinstance(task_id, str) else None,
        "source": "MOCK",
        "slots": [_unobserved(slot) for slot in slot_ids],
    }


def _color(state="UNKNOWN", name=None):
    if state == "KNOWN" and name in _COLOR_NAMES:
        return {"state": "KNOWN", "name": name, "source": "OPENCV_ROI"}
    if state == "NOT_APPLICABLE":
        return {"state": "NOT_APPLICABLE", "name": None, "source": None}
    return {"state": "UNKNOWN", "name": None, "source": None}


def _recognition(object_id=None, marker_id=None):
    return {
        "object_id": object_id,
        "marker_id": marker_id,
        "confidence": None,
    }


def _unobserved(slot):
    return {
        "slot_id": slot,
        "status": "UNOBSERVED",
        "reason": "NOT_OBSERVED",
        "color": _color("NOT_APPLICABLE"),
        "observation": None,
        "recognition": _recognition(),
        "photo": None,
    }


# ---------------------------------------------------------------------------
# observation / photo evidence
# ---------------------------------------------------------------------------


def _load_meta(base):
    path = base / "patrol" / "raw" / "meta.jsonl"
    result = {}
    if not _regular_non_symlink(path):
        return result
    try:
        with open(path, "r", encoding="utf-8") as fh:
            for line in fh:
                try:
                    entry = json.loads(line)
                except ValueError:
                    continue
                if isinstance(entry, dict) and _jpeg_basename(entry.get("file")):
                    name = entry["file"]
                    result[name] = entry if name not in result else None
    except (OSError, UnicodeError):
        return {}
    return result


def _window_path(base, window_file):
    if not isinstance(window_file, str) or not window_file:
        return None
    if not re.fullmatch(r"(?:windows/)?[A-Za-z0-9_-]+\.json", window_file):
        return None
    return base / "patrol" / window_file


def _raw_names(window):
    raw = window.get("raw_files")
    if isinstance(raw, str):
        raw = [raw]
    if not isinstance(raw, (list, tuple)):
        return []
    return list(dict.fromkeys(item for item in raw if _jpeg_basename(item)))


def _jpeg_basename(name):
    return isinstance(name, str) and re.fullmatch(r"[A-Za-z0-9_-]+\.(?i:jpe?g)", name) is not None


def _is_jpeg(path):
    try:
        with open(path, "rb") as fh:
            return fh.read(3) == _JPEG_MAGIC
    except (OSError, ValueError):
        return False


def _regular_non_symlink(path):
    try:
        if path.is_symlink() or not path.is_file():
            return False
        real = os.path.realpath(path)
        absolute = os.path.abspath(path)
        return os.path.normcase(real) == os.path.normcase(absolute)
    except (OSError, ValueError):
        return False


def _marker_boxes(frame, slot):
    markers = frame.get("markers")
    if not isinstance(markers, list):
        return [], []
    slot_markers, all_markers = [], []
    for marker in markers:
        if not isinstance(marker, dict):
            continue
        if marker.get("confirmed") is False or marker.get("reliable") is False:
            continue
        # slot_id is the expected catalog slot, not the observed slot.
        observed = marker.get("observed_slot")
        center = marker.get("center_px")
        if not isinstance(center, (list, tuple)) or len(center) != 2:
            continue
        if not (_finite_number(center[0]) and _finite_number(center[1])):
            continue
        side = marker.get("side_px")
        if isinstance(side, (list, tuple)):
            if len(side) != 2 or not all(_finite_number(v) for v in side):
                continue
            side_w, side_h = float(side[0]), float(side[1])
        elif _finite_number(side):
            side_w = side_h = float(side)
        else:
            continue
        if side_w <= 0 or side_h <= 0 or side_w > 10000 or side_h > 10000:
            continue
        cx, cy = float(center[0]), float(center[1])
        kind = str(marker.get("kind") or "").lower()
        if "occl" in kind or kind in ("negative", "reject"):
            continue
        box = (cx - side_w / 2.0, cy - side_h / 2.0, cx + side_w / 2.0, cy + side_h / 2.0)
        info = {
            "bbox": box,
            "object_id": _normalize_object_id(marker.get("object_id")),
            "marker_id": _normalize_marker_id(marker.get("marker_id")),
            "kind": kind,
        }
        all_markers.append(info)
        if observed == slot:
            slot_markers.append(info)
    return slot_markers, all_markers


def _detections(frame, slot):
    raw = frame.get("detections")
    if not isinstance(raw, list):
        return []
    result = []
    for det in raw:
        if not isinstance(det, dict):
            continue
        if _slot_id_of(det) != slot and det.get("slot_id") != slot:
            continue
        box = _bbox(det.get("bbox_px", det.get("bbox")), integers=False)
        if box is None:
            continue
        result.append(
            {
                "bbox": box,
                "object_id": _normalize_object_id(det.get("object_id")),
            }
        )
    return result


def _decidable(frame, slot):
    decidable = frame.get("decidable_slots")
    return isinstance(decidable, dict) and decidable.get(slot) is True


def _frame_time(frame, window):
    stamp = _valid_timestamp(frame.get("sim_stamp"))
    if stamp is None:
        return None
    low = _valid_timestamp(window.get("t0_sim"))
    high = _valid_timestamp(window.get("t1_sim"))
    if low is None or high is None or not low <= stamp <= high:
        return None
    return stamp


def _quality_status(frame):
    quality = frame.get("quality")
    status = quality.get("status") if isinstance(quality, dict) else None
    if not isinstance(status, str):
        status = frame.get("quality_status")
    return status.strip().upper() if isinstance(status, str) else ""


def _is_occluded(frame, slot):
    occlusion = frame.get("occlusion_slots")
    if isinstance(occlusion, dict):
        return occlusion.get(slot) is True
    return isinstance(occlusion, (list, tuple)) and slot in occlusion


def _evidence(base, window, window_file, frame, slot):
    stamp = _frame_time(frame, window)
    if stamp is None:
        return None
    if frame.get("accepted") is False:
        return None
    status = _quality_status(frame)
    if status in _REJECTED_QUALITY:
        return None
    markers, all_markers = _marker_boxes(frame, slot)
    detections = _detections(frame, slot)
    if not (_decidable(frame, slot) or markers or detections or _is_occluded(frame, slot)):
        return None
    return {
        "frame": frame,
        "window": window,
        "window_file": window_file,
        "sim_stamp": stamp,
        "markers": markers,
        "all_markers": all_markers,
        "detections": detections,
        "quality": status,
    }


def _photo_for(base, evidence, meta):
    raws = _raw_names(evidence["window"])
    if not raws:
        return None
    raw_dir = base / "patrol" / "raw"
    for name in raws:
        entry = meta.get(name)
        if not isinstance(entry, dict):
            continue
        if not _stamp_equal(entry.get("image_stamp_sim"), evidence["sim_stamp"]):
            continue
        path = raw_dir / name
        if not _regular_non_symlink(path) or not _is_jpeg(path):
            continue
        return {
            "file": name,
            "path": path,
            "station": entry.get("station") if isinstance(entry.get("station"), str) else None,
        }
    return None


def _stamp_equal(left, right):
    if not _finite_number(left) or not _finite_number(right):
        return False
    return float(left) == float(right)


def _confirms(marker, ledger):
    marker_id = ledger.get("marker_id")
    if marker["marker_id"] is None or (marker_id is not None and marker["marker_id"] != marker_id):
        return False
    if ledger["status"] == "OCCUPIED":
        return (marker["kind"] == "bin" and bool(ledger["object_id"])
                and marker["object_id"] == ledger["object_id"])
    return ledger["status"] == "EMPTY" and marker["kind"] == "placard"


# ---------------------------------------------------------------------------
# pixel colour classification
# ---------------------------------------------------------------------------


def _expanded(box, amount):
    return (box[0] - amount, box[1] - amount, box[2] + amount, box[3] + amount)


def _intersect(a, b):
    box = (max(a[0], b[0]), max(a[1], b[1]), min(a[2], b[2]), min(a[3], b[3]))
    return box if box[0] < box[2] and box[1] < box[3] else None


def _intersects(a, b):
    return _intersect(a, b) is not None


def _load_image(path):
    try:
        image = cv2.imread(str(path), cv2.IMREAD_COLOR)
    except (cv2.error, OSError, ValueError):
        return None
    if image is None or image.size == 0:
        return None
    return image


def _pixel_vote(pixels, neutral=False):
    if len(pixels) < 60:
        return None
    hue, sat, val = cv2.cvtColor(pixels.reshape(-1, 1, 3), cv2.COLOR_BGR2HSV)[:, 0].T
    warm = (hue >= 8) & (hue < 22) & (sat >= 75) & (val >= 45)
    brown = warm & (val < 120) & (sat < 140)
    chroma = (sat >= 65) & (val >= 40)
    masks = {
        "red": chroma & ((hue < 8) | (hue >= 173)),
        "orange": warm & ~brown,
        "brown": brown,
        "yellow": chroma & (hue >= 22) & (hue < 35),
        "green": chroma & (hue >= 35) & (hue < 86),
        "cyan": chroma & (hue >= 86) & (hue < 101),
        "blue": chroma & (hue >= 101) & (hue < 131),
        "purple": chroma & (hue >= 131) & (hue < 158),
        "pink": chroma & (hue >= 158) & (hue < 173),
    }
    if neutral:
        masks.update(white=(sat < 35) & (val >= 195), black=(sat < 35) & (val <= 55),
                     gray=(sat < 35) & (val > 55) & (val < 195))
    votes = {name: float(mask.mean()) for name, mask in masks.items()}
    name = max(votes, key=votes.get)
    return name if votes[name] >= 0.70 else None


def _colour_from_pixels(image, roi, marker, detections, all_markers):
    if roi is None or marker is None or marker["kind"] != "bin" or not marker["object_id"]:
        return None
    x1, y1, x2, y2 = marker["bbox"]
    side = x2 - x1
    cx, cy = (x1 + x2) / 2, (y1 + y2) / 2
    marker_masks = [_expanded(item["bbox"], (item["bbox"][2] - item["bbox"][0]) * 0.25)
                    for item in all_markers]

    def pixels(box):
        result = _intersect(roi, box)
        if result is None:
            return np.empty((0, 3), dtype=np.uint8)
        left, top, right, bottom = (round(value) for value in result)
        crop = image[top:bottom, left:right]
        mask = np.ones(crop.shape[:2], dtype=bool)
        for blocker in marker_masks:
            overlap = _intersect((left, top, right, bottom), blocker)
            if overlap:
                a, b, c, d = (round(value) for value in overlap)
                mask[b-top:d-top, a-left:c-left] = False
        return crop[mask]

    # With no attributed goods box, both strips beside the plate must agree.
    # The strip offsets follow the plate/bin geometry in this camera archive.
    votes = [_pixel_vote(pixels((cx + side * a, cy - .44 * side, cx + side * b, cy + .30 * side)))
             for a, b in ((-1.06, -.82), (.82, 1.06))]
    if votes[0] and votes[0] == votes[1]:
        return votes[0]
    if any(votes):
        # A conflicting strip cannot be promoted by a broad detection box.
        if all(votes):
            return None
    for detection in detections:
        box = detection["bbox"]
        if detection["object_id"] != marker["object_id"] or not _intersects(box, _expanded(marker["bbox"], 3)):
            continue
        sample = pixels(box)
        vote = _pixel_vote(sample, neutral=True)
        if vote in {"white", "gray", "black"}:
            region = pixels(roi)
            if not len(region) or abs(float(np.median(sample.max(axis=1))) - float(np.median(region.max(axis=1)))) < 25:
                return None
        return vote
    return None


# ---------------------------------------------------------------------------
# public API
# ---------------------------------------------------------------------------


def build_snapshot(run_dir: Path, task_id: str, slot_ids: list[str]) -> dict:
    """Build the read-only observation snapshot for one validated task."""
    requested = [slot for slot in slot_ids if isinstance(slot, str)] if isinstance(slot_ids, list) else []
    try:
        root = Path(run_dir).resolve(strict=True)
    except (OSError, RuntimeError, TypeError, ValueError):
        return _degraded(None, requested)
    run_id = root.name
    if not _valid_task_id(task_id) or not root.is_dir():
        return _degraded(None, requested, run_id)
    base = _resolve_base(root, task_id)
    inventory = _load_inventory(base)
    if not inventory or (inventory.get("run_id"), inventory.get("task_id")) != (run_id, task_id):
        return _degraded(None, requested, run_id)
    source = inventory.get("source")
    source = source.strip().upper() if isinstance(source, str) else ""
    if source not in ("LIVE_ARUCO", "MOCK"):
        source = "MOCK"

    ledger = _ledger(inventory)
    observations = _read_json(base / "patrol" / "observations.json")
    windows = observations if isinstance(observations, list) else []
    meta = _load_meta(base) if source == "LIVE_ARUCO" else {}

    # Gather valid evidence per slot.
    evidence_by_slot = {slot: [] for slot in requested}
    for window in windows:
        if not isinstance(window, dict):
            continue
        if (window.get("ok") is not True or window.get("paused") or window.get("stopped")
                or not isinstance(window.get("station"), str) or not window["station"]):
            continue
        targets = _target_slots(window)
        window_file = window.get("window_file")
        if not isinstance(window_file, str):
            continue
        frames_path = _window_path(base, window_file)
        if frames_path is None:
            continue
        frames = _read_json(frames_path)
        if not isinstance(frames, list):
            continue
        for frame in frames:
            if not isinstance(frame, dict):
                continue
            for slot in requested:
                if slot not in targets:
                    continue
                info = _evidence(base, window, window_file, frame, slot)
                if info is not None:
                    evidence_by_slot[slot].append(info)

    result_slots = []
    for slot in requested:
        entry = ledger.get(slot, {"status": None, "object_id": None, "marker_id": None})
        anomaly = _anomaly_reason(inventory, slot)
        evidence = evidence_by_slot.get(slot, [])
        if not evidence:
            result_slots.append(_unobserved(slot))
            continue

        photo_evidence = []
        for info in evidence:
            raw = _photo_for(base, info, meta) if source == "LIVE_ARUCO" else None
            if raw is not None:
                info = dict(info)
                info["raw"] = raw
                photo_evidence.append(info)
        def key(info):
            return (info["quality"] not in _LOW_QUALITY,
                    any(_confirms(marker, entry) for marker in info["markers"]), info["sim_stamp"])

        best = max(evidence, key=key)
        candidates = [info for info in photo_evidence if key(info)[:2] == key(best)[:2]]
        selected = max(candidates, key=key) if candidates else best

        reasons = []
        selected_markers = selected["markers"]
        confirmed_marker = next((marker for marker in selected_markers if _confirms(marker, entry)), None)
        chosen_marker = confirmed_marker or (selected_markers[0] if len(selected_markers) == 1 else None)
        if anomaly:
            status = "REVIEW_REQUIRED"
            reasons.append(anomaly)
        if any(_is_occluded(info["frame"], slot) for info in evidence):
            status = "REVIEW_REQUIRED"
            reasons.append("OCCLUDED")
        if not reasons:
            if selected["quality"] in _LOW_QUALITY:
                status = "PENDING"
                reasons.append("LOW_QUALITY")
            elif not selected_markers:
                status = "PENDING"
                reasons.append("NO_MARKER")
            elif confirmed_marker:
                status = entry["status"]
            else:
                status = "PENDING"
                reasons.append("UNCONFIRMED")
        reason = reasons[0] if reasons else None

        recognition = _recognition()
        if chosen_marker is not None:
            recognition = _recognition(chosen_marker["object_id"], chosen_marker["marker_id"])

        image = None
        raw = selected.get("raw")
        photo = None
        w = h = 0
        roi = None
        if raw is not None:
            image = _load_image(raw["path"])
            if image is not None:
                h, w = image.shape[:2]
                roi = _slots_roi(selected["frame"], slot, w, h)
                capture_id = _capture_id(run_id, task_id, selected["window_file"], raw["file"])
                station = selected["window"]["station"]
                photo = {
                    "run_id": run_id,
                    "slot_id": slot,
                    "capture_id": capture_id,
                    "file": raw["file"],
                    "url": PHOTO_ROUTE
                    + "?"
                    + urlencode(
                        {"run_id": run_id, "slot_id": slot, "capture_id": capture_id}
                    ),
                    "station_id": station,
                    "sim_time_s": selected["sim_stamp"],
                    "width": int(w),
                    "height": int(h),
                    "roi_xyxy": list(roi) if roi is not None else None,
                }

        if status == "EMPTY" or status == "UNOBSERVED":
            color = _color("NOT_APPLICABLE")
        elif image is not None and source == "LIVE_ARUCO" and status == "OCCUPIED":
            name = _colour_from_pixels(
                image, roi, confirmed_marker, selected["detections"], selected["all_markers"]
            )
            color = _color("KNOWN", name) if name else _color("UNKNOWN")
        elif entry["status"] == "OCCUPIED":
            color = _color("UNKNOWN")
        else:
            color = _color("NOT_APPLICABLE")

        observation = None
        if selected["sim_stamp"] is not None:
            station = selected["window"]["station"]
            observation = {
                "station_id": station,
                "sim_time_s": float(selected["sim_stamp"]),
            }

        result_slots.append(
            {
                "slot_id": slot,
                "status": status,
                "reason": reason,
                "color": color,
                "observation": observation,
                "recognition": recognition,
                "photo": photo,
            }
        )

    return {
        "schema": SCHEMA,
        "run_id": run_id,
        "task_id": task_id,
        "source": source,
        "slots": result_slots,
    }


def _slots_roi(frame, slot, width, height):
    rois = frame.get("slot_rois")
    if not isinstance(rois, dict):
        return None
    entry = rois.get(slot)
    if isinstance(entry, dict):
        entry = entry.get("bbox_px", entry.get("bbox"))
    box = _bbox(entry, width, height, integers=False)
    return (math.floor(box[0]), math.floor(box[1]), math.ceil(box[2]), math.ceil(box[3])) if box else None


def _capture_id(run_id, task_id, window_file, raw_basename):
    material = "\n".join((run_id, task_id, window_file, raw_basename))
    return hashlib.sha256(material.encode("utf-8")).hexdigest()


def resolve_photo(
    snapshot: dict, run_dir: Path, run_id: str, slot_id: str, capture_id: str
) -> Path | None:
    """Return the allowlisted JPEG path for an exactly matching snapshot entry."""
    if (not isinstance(snapshot, dict) or snapshot.get("schema") != SCHEMA
            or snapshot.get("source") != "LIVE_ARUCO"):
        return None
    if (
        not isinstance(run_id, str)
        or not isinstance(slot_id, str)
        or not isinstance(capture_id, str)
        or not _CAPTURE_RE.fullmatch(capture_id)
        or snapshot.get("run_id") != run_id
        or snapshot.get("task_id") is not None
        and not isinstance(snapshot.get("task_id"), str)
    ):
        return None
    task_id = snapshot.get("task_id")
    if not _valid_task_id(task_id):
        return None
    slots = snapshot.get("slots")
    if not isinstance(slots, list):
        return None
    match = None
    for slot in slots:
        if isinstance(slot, dict) and slot.get("slot_id") == slot_id:
            match = slot
            break
    if not isinstance(match, dict):
        return None
    photo = match.get("photo")
    if not isinstance(photo, dict):
        return None
    if (
        photo.get("run_id") != run_id
        or photo.get("slot_id") != slot_id
        or photo.get("capture_id") != capture_id
    ):
        return None
    name = photo.get("file")
    if not isinstance(name, str) or not name or "\x00" in name:
        return None
    if Path(name.replace("\\", "/")).name != name or name in (".", ".."):
        return None
    if not name.lower().endswith((".jpg", ".jpeg")):
        return None
    try:
        root = Path(run_dir).resolve(strict=True)
    except (OSError, RuntimeError, TypeError, ValueError):
        return None
    if not root.is_dir() or root.name != run_id:
        return None
    base = _resolve_base(root, task_id)
    raw_dir = base / "patrol/raw"
    inventory = _load_inventory(base) or {}
    if (inventory.get("run_id"), inventory.get("task_id"), inventory.get("source")) != (run_id, task_id, "LIVE_ARUCO"):
        return None
    stamp = photo.get("sim_time_s")
    meta = _load_meta(base).get(name) or {}
    observation = match.get("observation")
    if (not isinstance(observation, dict) or observation.get("station_id") != photo.get("station_id")
            or not _stamp_equal(observation.get("sim_time_s"), stamp)
            or not _stamp_equal(meta.get("image_stamp_sim"), stamp)):
        return None
    windows = _read_json(base / "patrol/observations.json")
    if not isinstance(windows, list):
        return None
    for window in windows:
        if (not isinstance(window, dict) or window.get("ok") is not True or window.get("paused")
                or window.get("stopped") or window.get("station") != photo.get("station_id")
                or slot_id not in _target_slots(window) or name not in _raw_names(window)):
            continue
        window_file = window.get("window_file")
        window_path = _window_path(base, window_file)
        if window_path is None or capture_id != _capture_id(run_id, task_id, window_file, name):
            continue
        frames = _read_json(window_path)
        if isinstance(frames, list) and any(
            isinstance(frame, dict) and _stamp_equal(frame.get("sim_stamp"), stamp)
            and _evidence(base, window, window_file, frame, slot_id) is not None
            for frame in frames
        ):
            break
    else:
        return None
    candidate = raw_dir / name
    try:
        resolved_raw = raw_dir.resolve(strict=True)
        resolved = candidate.resolve(strict=True)
    except (OSError, RuntimeError):
        return None
    if os.path.normcase(str(resolved.parent)) != os.path.normcase(str(resolved_raw)):
        return None
    if not _regular_non_symlink(candidate) or not _is_jpeg(candidate):
        return None
    return candidate

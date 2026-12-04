#!/usr/bin/env python3
"""Reference-based evaluation for W2.54-B2-A.

IMPORTANT
  * This file is the ONLY place that reads scene ground truth, and it reads it
    only AFTER detection has been written by run_experiment.py.
  * Reference boxes are projections of the designed 3-D tote boxes, not human
    pixel annotations.  The script reports match counts and IoUs; it does not
    claim calibrated precision/recall.
  * W2.50 evidence results carry a camera yaw that, in several frames, lags the
    image by up to ~8 deg (see the report).  To keep the evaluation fair, the
    evaluation camera yaw is refined against the *decoded marker bearings*
    recorded by W2.50 perception.py.  The detector never sees this correction.
    Both the raw and refined residuals are recorded.

Usage
  python src/eval_reference.py --tag v2
"""
from __future__ import annotations

import argparse
import json
import math
from pathlib import Path

import cv2
import numpy as np

HERE = Path(__file__).resolve().parent
BASE = HERE.parent
ROOT = BASE.parents[1]
W50 = ROOT / "modules" / "vision_pipeline"

CAM_W, CAM_H = 960, 540
CAM_HFOV = 1.1
FX = (CAM_W / 2.0) / math.tan(CAM_HFOV / 2.0)
CAM_MOUNT = (0.08, 0.0, 0.55)
BIN_SIZE = (0.42, 0.55, 0.30)
REF_MIN_W = 18.0
REF_MIN_H = 14.0
REF_MIN_VISIBLE = 0.25
MATCH_IOU = 0.30
PARTIAL_IOU = 0.12
YAW_SPAN_DEG = 25.0
YAW_STEP_DEG = 0.05


def project(pt, cam):
    cx, cy, cz, yaw = cam
    d = np.asarray(pt, np.float64) - np.array([cx, cy, cz])
    fwd = np.array([math.cos(yaw), math.sin(yaw), 0.0])
    right = np.array([math.sin(yaw), -math.cos(yaw), 0.0])
    down = np.array([0.0, 0.0, -1.0])
    z = float(d @ fwd)
    if z <= 0.05:
        return None
    x = float(d @ right)
    y = float(d @ down)
    return (FX * x / z + CAM_W / 2.0, FX * y / z + CAM_H / 2.0, z)


def camera_from_robot(robot: dict, yaw: float) -> tuple:
    ox, oy, oz = CAM_MOUNT
    return (
        robot["x"] + ox * math.cos(yaw) - oy * math.sin(yaw),
        robot["y"] + ox * math.sin(yaw) + oy * math.cos(yaw),
        oz,
        yaw,
    )


def project_box(center, size, cam):
    cx, cy, cz = center
    sx, sy, sz = size
    pts = []
    for dx in (-sx / 2, sx / 2):
        for dy in (-sy / 2, sy / 2):
            for dz in (-sz / 2, sz / 2):
                p = project((cx + dx, cy + dy, cz + dz), cam)
                if p is not None:
                    pts.append(p)
    if len(pts) < 4:
        return None
    u = [p[0] for p in pts]
    v = [p[1] for p in pts]
    x1, x2 = max(0.0, min(u)), min(CAM_W, max(u))
    y1, y2 = max(0.0, min(v)), min(CAM_H, max(v))
    raw_area = (max(u) - min(u)) * (max(v) - min(v))
    clip_area = max(0.0, x2 - x1) * max(0.0, y2 - y1)
    return {
        "bbox_xyxy": [round(x1, 1), round(y1, 1), round(x2, 1), round(y2, 1)],
        "width_px": round(x2 - x1, 1),
        "height_px": round(y2 - y1, 1),
        "raw_bbox": [round(min(u), 1), round(min(v), 1), round(max(u), 1), round(max(v), 1)],
        "visible_frac": round(clip_area / raw_area, 3) if raw_area > 0 else 0.0,
        "mean_depth_m": round(float(np.mean([p[2] for p in pts])), 3),
    }


def iou(a, b):
    ax1, ay1, ax2, ay2 = a
    bx1, by1, bx2, by2 = b
    iw = max(0.0, min(ax2, bx2) - max(ax1, bx1))
    ih = max(0.0, min(ay2, by2) - max(ay1, by1))
    inter = iw * ih
    union = max(1e-6, (ax2 - ax1) * (ay2 - ay1) + (bx2 - bx1) * (by2 - by1) - inter)
    return inter / union


def center_in(bbox, pt):
    return bbox[0] <= pt[0] <= bbox[2] and bbox[1] <= pt[1] <= bbox[3]


def marker_world_points(gt: dict) -> dict:
    pts = {}
    for b in gt["bins"]:
        if b.get("marker_plate_center_world"):
            pts[int(b["marker_id"])] = tuple(b["marker_plate_center_world"])
    for s in gt["slots"]:
        if s.get("marker_id") is not None and s.get("marker_kind") == "empty_placard":
            pts[int(s["marker_id"])] = tuple(s["pose_world"])
    return pts


def _residual(cam: tuple, pairs: list[tuple]) -> float | None:
    vals = []
    for center_px, world in pairs:
        p = project(world, cam)
        if p is None:
            continue
        vals.append(math.dist((center_px[0], center_px[1]), (p[0], p[1])))
    return float(np.mean(vals)) if vals else None


def analyse_pose(entry: dict, gt_points: dict) -> dict | None:
    """Recover an evaluation camera yaw from decoded marker bearings.

    Camera position comes from the recorded robot pose; the yaw is searched in
    ±25 deg around the recorded value.  No box, contour or detector output is
    involved — only marker identity + centre pixels.
    """
    pose = entry.get("pose") or {}
    src = pose.get("source")
    if not src:
        return None
    path = ROOT / src
    if not path.exists():
        return None
    r = json.loads(path.read_text(encoding="utf-8"))
    robot = r.get("robot_pose_world")
    if not robot:
        return None
    pairs = []
    for d in r.get("detections", []):
        mid = d.get("marker_id")
        # only final state markers carry the scene_ground_truth binding;
        # early iteration_anchor frames also contain `slot_anchor` markers whose
        # ids are reused for a different role, so they must not be mixed in.
        if d.get("kind") not in ("bin", "empty_placard"):
            continue
        if mid is None or int(mid) not in gt_points:
            continue
        pairs.append((d["center_px"], gt_points[int(mid)]))
    if not pairs:
        return None
    raw_cam = (r["camera_world_pose"]["x"], r["camera_world_pose"]["y"],
               r["camera_world_pose"]["z"], r["camera_world_pose"]["yaw"])
    best = None
    for step in range(int(round(-YAW_SPAN_DEG / YAW_STEP_DEG)),
                      int(round(YAW_SPAN_DEG / YAW_STEP_DEG)) + 1):
        yaw = raw_cam[3] + math.radians(step * YAW_STEP_DEG)
        cam = camera_from_robot(robot, yaw)
        res = _residual(cam, pairs)
        if res is None:
            continue
        if best is None or res < best[0]:
            best = (res, yaw, cam)
    if best is None:
        return None
    res, yaw, cam = best
    return {
        "recorded_yaw_rad": round(raw_cam[3], 5),
        "refined_yaw_rad": round(yaw, 5),
        "yaw_delta_deg": round(math.degrees(yaw - raw_cam[3]), 2),
        "raw_residual_px": round(_residual(raw_cam, pairs) or -1.0, 2),
        "refined_residual_px": round(res, 2),
        "markers_used": len(pairs),
        "camera_world_refined": {"x": round(cam[0], 4), "y": round(cam[1], 4),
                                 "z": cam[2], "yaw": round(cam[3], 5)},
    }


def match_boxes(refs, cands):
    pairs = []
    for ri, r in enumerate(refs):
        for ci, c in enumerate(cands):
            v = iou(r["bbox_xyxy"], c["bbox_xyxy"])
            pairs.append((v, ri, ci))
    pairs.sort(reverse=True)
    ref_used, cand_used, matches = set(), set(), []
    for v, ri, ci in pairs:
        if ri in ref_used or ci in cand_used:
            continue
        r, c = refs[ri], cands[ci]
        cx = (c["bbox_xyxy"][0] + c["bbox_xyxy"][2]) / 2
        cy = (c["bbox_xyxy"][1] + c["bbox_xyxy"][3]) / 2
        if v >= MATCH_IOU or (v >= PARTIAL_IOU and center_in(r["bbox_xyxy"], (cx, cy))):
            ref_used.add(ri)
            cand_used.add(ci)
            matches.append({"ref_id": r["ref_id"], "detection_id": c["detection_id"],
                            "iou": round(float(v), 3)})
    return refs, cands, ref_used, cand_used, matches


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--tag", required=True)
    args = ap.parse_args()

    res_root = BASE / "results" / args.tag
    manifest = json.loads((res_root / "dataset_manifest.json").read_text(encoding="utf-8"))
    all_dets = json.loads((res_root / "detections_all.json").read_text(encoding="utf-8"))
    gt = json.loads((W50 / "scene_ground_truth.json").read_text(encoding="utf-8"))
    gt_points = marker_world_points(gt)
    bins = gt["bins"]

    by_method: dict[str, dict[str, list]] = {}
    for d in all_dets:
        by_method.setdefault(d["detection_method"], {}).setdefault(
            d["image_id"], []).append(d)

    methods = sorted(by_method)
    per_method = {m: {"refs": 0, "refs_matched": 0, "candidates": 0,
                      "candidates_matched": 0} for m in methods}
    rows = []
    for entry in manifest:
        if not entry.get("evaluation_eligible"):
            continue
        pose = entry.get("pose")
        if not pose or not pose.get("reliable"):
            continue
        rack = entry["target_rack"]
        prefix = {"rack_a": "a_", "rack_b": "b_", "rack_c": "c_"}[rack]
        pose_info = analyse_pose(entry, gt_points)
        if not pose_info:
            raise RuntimeError(f"no usable marker for reference pose: {entry['image_id']}")
        camd = pose_info["camera_world_refined"]
        cam = (camd["x"], camd["y"], camd["z"], camd["yaw"])

        refs = []
        for b in bins:
            if not b["slot_id"].startswith(prefix):
                continue
            pb = project_box(tuple(b["center_world"]), BIN_SIZE, cam)
            if not pb:
                continue
            if pb["width_px"] < REF_MIN_W or pb["height_px"] < REF_MIN_H:
                continue
            if pb["visible_frac"] < REF_MIN_VISIBLE:
                continue
            refs.append({"ref_id": b["bin_id"], "slot_id": b["slot_id"],
                         "marker_id": b["marker_id"], **pb})

        row = {
            "image_id": entry["image_id"],
            "target_rack": rack,
            "pose": pose_info,
            "refs_visible": len(refs),
            "references": refs,
            "methods": {},
        }
        for method in methods:
            cands = [d for d in by_method.get(method, {}).get(entry["image_id"], [])
                     if d["candidate_class"] == "CANDIDATE"]
            refs2, cands2, ref_used, cand_used, matches = match_boxes(refs, cands)
            for ri, r in enumerate(refs2):
                r["matched"] = ri in ref_used
            for ci, c in enumerate(cands2):
                c["matched"] = ci in cand_used
            n_ref_m = len(ref_used)
            per_method[method]["refs"] += len(refs)
            per_method[method]["refs_matched"] += n_ref_m
            per_method[method]["candidates"] += len(cands)
            per_method[method]["candidates_matched"] += len(cand_used)
            row["methods"][method] = {
                "refs_matched": n_ref_m,
                "candidates": len(cands),
                "candidates_matched": len(cand_used),
                "candidates_unmatched": [c["detection_id"] for ci, c in enumerate(cands2)
                                         if ci not in cand_used],
                "matches": matches,
            }
            if method == "geom_rect":
                row["refs_matched"] = n_ref_m
                row["candidates"] = len(cands)
                row["candidates_matched"] = len(cand_used)
                row["candidates_unmatched"] = row["methods"][method]["candidates_unmatched"]
                row["matches"] = matches
        rows.append(row)

        # evaluation-only overlay (GT drawn here; never fed to the detector)
        bgr = cv2.imread(entry["path"])
        for r in refs:
            x1, y1, x2, y2 = [int(round(v)) for v in r["bbox_xyxy"]]
            cv2.rectangle(bgr, (x1, y1), (x2, y2), (230, 200, 40), 2)
            cv2.putText(bgr, f"REF {r['slot_id']}", (x1, max(14, y1 - 4)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 0, 0), 3, cv2.LINE_AA)
            cv2.putText(bgr, f"REF {r['slot_id']}", (x1, max(14, y1 - 4)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.45, (230, 200, 40), 1, cv2.LINE_AA)
        for d in by_method.get("geom_rect", {}).get(entry["image_id"], []):
            if d["candidate_class"] != "CANDIDATE":
                continue
            x1, y1, x2, y2 = d["bbox_xyxy"]
            color = (70, 200, 70) if d.get("matched") else (60, 60, 230)
            cv2.rectangle(bgr, (x1, y1), (x2, y2), color, 2)
            cv2.putText(bgr, f"{d['heuristic_score']:.2f}", (x1, y2 + 13),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.42, color, 1, cv2.LINE_AA)
        banner = (f"{entry['image_id']}  refs {row['refs_matched']}/{len(refs)}  "
                  f"cand {row['candidates_matched']}/{row['candidates']}  "
                  f"yaw_delta={pose_info['yaw_delta_deg']:+.1f}deg")
        cv2.rectangle(bgr, (0, 0), (bgr.shape[1], 26), (25, 25, 25), -1)
        cv2.putText(bgr, banner, (8, 18), cv2.FONT_HERSHEY_SIMPLEX, 0.52,
                    (240, 240, 240), 1, cv2.LINE_AA)
        out = BASE / "outputs" / args.tag / entry["image_id"] / "06_reference_match.png"
        out.parent.mkdir(parents=True, exist_ok=True)
        cv2.imwrite(str(out), bgr)

    result = {
        "tag": args.tag,
        "note": ("Reference boxes are 3-D design-box projections through a camera pose "
                 "whose yaw is aligned to decoded marker bearings for evaluation only. "
                 "Not human annotations; counts/IoU only, no calibrated precision/recall."),
        "images_evaluated": len(rows),
        "reference_boxes": per_method["geom_rect"]["refs"],
        "reference_boxes_matched": per_method["geom_rect"]["refs_matched"],
        "candidate_boxes": per_method["geom_rect"]["candidates"],
        "candidate_boxes_matched": per_method["geom_rect"]["candidates_matched"],
        "per_method": per_method,
        "per_image": rows,
    }
    (res_root / "eval_reference.json").write_text(json.dumps(result, indent=1),
                                                  encoding="utf-8")
    print(f"images={len(rows)}")
    for m in methods:
        p = per_method[m]
        print(f"  {m:14s} refs {p['refs_matched']}/{p['refs']}  "
              f"candidates {p['candidates']}  matched {p['candidates_matched']}")
    print("  yaw corrections (deg): " + ", ".join(
        f"{r['image_id'].split('__')[-1]}:{r['pose']['yaw_delta_deg']:+.1f}"
        for r in rows))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

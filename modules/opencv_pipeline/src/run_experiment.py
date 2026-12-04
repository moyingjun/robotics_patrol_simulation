#!/usr/bin/env python3
"""W2.54-B2-A experiment runner.

Builds a manifest of real archived Gazebo camera frames, runs all three
OpenCV candidate generators, writes visual evidence and consumer-facing JSON.

Usage
  python src/run_experiment.py --params config/params_v1.json --tag v1
  python src/run_experiment.py --params config/params_v2.json --tag v2
"""
from __future__ import annotations

import argparse
import hashlib
import json
import os
import shutil
from pathlib import Path

import cv2
import numpy as np

import detector as D

HERE = Path(__file__).resolve().parent
BASE = HERE.parent                      # modules/w2_54_b2_a_opencv
ROOT = BASE.parents[1]                  # repository root
W50 = ROOT / "modules" / "vision_pipeline"

EVIDENCE_STATIONS = [
    "close_a_m", "oblique_a_m", "obs_a_m_west_1", "obs_b_m_west", "obs_c_m_west",
]
STATION_TO_RACK = {
    "close_a_m": "rack_a",
    "oblique_a_m": "rack_a",
    "obs_a_m_west_1": "rack_a",
    "obs_b_m_west": "rack_b",
    "obs_c_m_west": "rack_c",
}
CAPTURE_SETS = [("ev", ""), ("i1", "iteration1_anchor/"), ("r2", "run2/")]


def sha256(path: Path) -> str:
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def _result_pose(result_path: Path) -> dict | None:
    if not result_path.exists():
        return None
    r = json.loads(result_path.read_text(encoding="utf-8"))
    cam = r.get("camera_world_pose")
    rob = r.get("robot_pose_world")
    if not cam or not rob:
        return None
    return {
        "camera_world": {"x": cam["x"], "y": cam["y"], "z": cam["z"], "yaw": cam["yaw"]},
        "robot_world": {"x": rob["x"], "y": rob["y"], "yaw": rob["yaw"]},
        "source": str(result_path.relative_to(ROOT)).replace(os.sep, "/"),
        "reliable": True,
    }


def build_manifest() -> list[dict]:
    entries: list[dict] = []
    for tag, sub in CAPTURE_SETS:
        base = W50 / "evidence" / sub
        for station in EVIDENCE_STATIONS:
            img = base / "frames" / f"{station}.png"
            if not img.exists():
                raise FileNotFoundError(img)
            entries.append({
                "image_id": f"{tag}__{station}",
                "path": str(img),
                "path_rel": str(img.relative_to(ROOT)).replace(os.sep, "/"),
                "sha256": sha256(img),
                "group": f"w250_{tag}",
                "role": "SEMANTIC_BINS",
                "station": station,
                "target_rack": STATION_TO_RACK[station],
                "capture_source": f"W2.50 evidence/{sub or 'frames'} (real Gazebo camera)",
                "pose": _result_pose(base / "results" / f"{station}.json"),
                "evaluation_eligible": True,
            })

    # four additional real semantic frames from W2.50 patrol runs (pose left out of
    # reference evaluation: these records can carry up to ~70 deg yaw lag, see W2.50)
    for run_dir in sorted((W50 / "runs").glob("run_*")):
        img = run_dir / "frames" / "obs_a_m_west_1.png"
        if not img.exists():
            continue
        obs_file = run_dir / "observation_results.json"
        pose = None
        if obs_file.exists():
            obs = json.loads(obs_file.read_text(encoding="utf-8")).get("observations", [])
            hit = [o for o in obs if o.get("observation_id") == "obs_a_m_west_1"]
            if hit and hit[0].get("semantic", {}).get("camera_world_pose"):
                cam = hit[0]["semantic"]["camera_world_pose"]
                pose = {
                    "camera_world": {"x": cam["x"], "y": cam["y"], "z": cam["z"], "yaw": cam["yaw"]},
                    "robot_world": hit[0]["semantic"].get("robot_pose_world"),
                    "source": str(obs_file.relative_to(ROOT)).replace(os.sep, "/"),
                    "reliable": False,
                    "note": "pose sampled by the patrol recorder; yaw-lag risk (W2.50 §5.2)",
                }
        entries.append({
            "image_id": f"run__{run_dir.name}",
            "path": str(img),
            "path_rel": str(img.relative_to(ROOT)).replace(os.sep, "/"),
            "sha256": sha256(img),
            "group": "w250_runs",
            "role": "SEMANTIC_BINS",
            "station": "obs_a_m_west_1",
            "target_rack": "rack_a",
            "capture_source": f"W2.50 {run_dir.name} (real Gazebo camera)",
            "pose": pose,
            "evaluation_eligible": False,
        })

    # legacy W2.46/W2.52 archive frames: same warehouse, captured before the W2.50
    # semantic bins existed.  They contain no target totes and act as negative
    # stress images (shelf structure, cardboard boxes, empty bays).
    seen = set(EVIDENCE_STATIONS)
    for img in sorted((W50 / "vision" / "frames").glob("*.png")):
        if ".semantic." in img.name:
            continue
        station = img.stem
        if station in seen:
            continue
        entries.append({
            "image_id": f"legacy__{station}",
            "path": str(img),
            "path_rel": str(img.relative_to(ROOT)).replace(os.sep, "/"),
            "sha256": sha256(img),
            "group": "w246_legacy",
            "role": "LEGACY_NO_SEMANTIC_BINS",
            "station": station,
            "target_rack": None,
            "capture_source": "W2.46/W2.52 archive (same warehouse, pre-W2.50 bins)",
            "pose": None,
            "evaluation_eligible": False,
        })
    return entries


def _banner(img: np.ndarray, text: str) -> np.ndarray:
    out = img.copy()
    cv2.rectangle(out, (0, 0), (out.shape[1], 26), (25, 25, 25), -1)
    cv2.putText(out, text, (8, 18), cv2.FONT_HERSHEY_SIMPLEX, 0.52,
                (240, 240, 240), 1, cv2.LINE_AA)
    return out


def _hsv_visual(bgr: np.ndarray, hsv_debug: dict) -> np.ndarray:
    vis = (bgr.astype(np.float32) * 0.35).astype(np.uint8)
    mask = hsv_debug.get("hsv_mask")
    if mask is not None and mask.any():
        overlay = np.zeros_like(bgr)
        overlay[mask > 0] = (70, 220, 70)
        vis = cv2.addWeighted(vis, 1.0, overlay, 0.65, 0)
    modes = hsv_debug.get("hsv_modes", [])
    text = "adaptive hue modes (OpenCV H): " + (", ".join(str(m) for m in modes) or "none")
    return _banner(vis, text)


def _contour_visual(bgr: np.ndarray, dets: list[dict]) -> np.ndarray:
    vis = bgr.copy()
    for d in dets:
        pts = np.asarray(d["contour"], dtype=np.int32).reshape(-1, 1, 2)
        color = (70, 200, 70) if d["candidate_class"] == D.CANDIDATE else (90, 90, 220)
        cv2.polylines(vis, [pts], True, color, 2)
    return _banner(vis, f"candidate contours: {len(dets)}")


def _save(path: Path, img: np.ndarray) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    cv2.imwrite(str(path), img)


SCHEMA_VERSION = "w254.b2a.candidate.v1"


def run(args) -> dict:
    params = D.load_params(args.params)
    config_sha = hashlib.sha256(
        json.dumps(params, sort_keys=True, separators=(",", ":")).encode()
    ).hexdigest()
    tag = args.tag
    manifest = build_manifest()
    out_root = BASE / "outputs" / tag
    res_root = BASE / "results" / tag
    res_root.mkdir(parents=True, exist_ok=True)

    all_records = []
    per_image = []
    per_method_counts = {m: {"candidates": 0, "unknown": 0, "images_with_candidates": 0}
                         for m in D.METHODS}
    quality_counts = {"OK": 0, "LOW_QUALITY": 0}

    for entry in manifest:
        bgr = cv2.imread(entry["path"])
        if bgr is None:
            raise RuntimeError(f"cannot read {entry['path']}")
        image_id = entry["image_id"]

        hsv_debug: dict = {}
        D.hsv_candidates(bgr, params, hsv_debug)
        canny_debug: dict = {}
        D.canny_candidates(bgr, params, canny_debug)
        geom, quality = D.detect(bgr, "geom_rect", params)
        hsv_dets, _ = D.detect(bgr, "hsv_adaptive", params)
        canny_dets, _ = D.detect(bgr, "canny_contour", params)
        quality_counts[quality["status"]] += 1

        method_out = {"hsv_adaptive": hsv_dets, "canny_contour": canny_dets,
                      "geom_rect": geom}
        image_rec = {
            "image_id": image_id,
            "image_path": entry["path_rel"],
            "image_sha256": entry["sha256"],
            "group": entry["group"],
            "role": entry["role"],
            "station": entry["station"],
            "target_rack": entry["target_rack"],
            "quality": quality,
            "methods": {},
        }
        for method, dets in method_out.items():
            for i, d in enumerate(dets):
                d["image_id"] = image_id
                d["detection_id"] = f"{image_id}-{method}-{i:02d}"
            n_c = sum(1 for d in dets if d["candidate_class"] == D.CANDIDATE)
            n_u = len(dets) - n_c
            per_method_counts[method]["candidates"] += n_c
            per_method_counts[method]["unknown"] += n_u
            if n_c:
                per_method_counts[method]["images_with_candidates"] += 1
            image_rec["methods"][method] = {
                "candidate_count": n_c,
                "unknown_count": n_u,
                "detections": dets,
            }
            for d in dets:
                all_records.append({
                    "schema_version": SCHEMA_VERSION,
                    "image_id": image_id,
                    "image_sha256": entry["sha256"],
                    "image_path": entry["path_rel"],
                    "station": entry["station"],
                    "target_rack": entry["target_rack"],
                    "detection_id": d["detection_id"],
                    "detection_method": method,
                    "bbox_xyxy": d["bbox_xyxy"],
                    "contour": d["contour"],
                    "candidate_class": d["candidate_class"],
                    "heuristic_score": d["heuristic_score"],
                    "score_calibrated": False,
                    "quality_status": quality["status"],
                    "reject_reason": d["reject_reason"],
                    "config_sha256": config_sha,
                    "features": d["features"],
                })

        per_image.append({
            "image_id": image_id,
            "group": entry["group"],
            "role": entry["role"],
            "quality_status": quality["status"],
            "quality_reasons": quality["reasons"],
            "candidates": {m: image_rec["methods"][m]["candidate_count"] for m in D.METHODS},
            "unknowns": {m: image_rec["methods"][m]["unknown_count"] for m in D.METHODS},
        })

        if not args.no_images:
            idir = out_root / image_id
            _save(idir / "01_original.png",
                  _banner(bgr, f"{image_id}  {bgr.shape[1]}x{bgr.shape[0]}  "
                               f"quality={quality['status']}"))
            _save(idir / "02_hsv_mask.png", _hsv_visual(bgr, hsv_debug))
            _save(idir / "03_canny.png",
                  _banner(cv2.cvtColor(canny_debug.get("canny", np.zeros(bgr.shape[:2], np.uint8)),
                                       cv2.COLOR_GRAY2BGR),
                          f"canny edges ({int((canny_debug.get('canny', 0) > 0).sum())} px)"))
            _save(idir / "04_candidate_contours.png", _contour_visual(bgr, geom))
            _save(idir / "05_final_overlay.png", D.draw_result(bgr, quality, geom, "geom_rect"))

    summary = {
        "schema_version": SCHEMA_VERSION,
        "tag": tag,
        "config_sha256": config_sha,
        "params_file": str(Path(args.params).resolve()) if args.params else None,
        "params": params,
        "image_count": len(manifest),
        "groups": {g: sum(1 for e in manifest if e["group"] == g)
                   for g in sorted({e["group"] for e in manifest})},
        "quality_counts": quality_counts,
        "per_method": per_method_counts,
        "per_image": per_image,
    }
    (res_root / "detections_all.json").write_text(
        json.dumps(all_records, indent=1), encoding="utf-8")
    final = [r for r in all_records if r["detection_method"] == "geom_rect"]
    (res_root / "detections_final.json").write_text(
        json.dumps(final, indent=1), encoding="utf-8")
    (res_root / "dataset_manifest.json").write_text(
        json.dumps(manifest, indent=1), encoding="utf-8")
    (res_root / "summary.json").write_text(
        json.dumps(summary, indent=1), encoding="utf-8")

    _contact_sheets(out_root, [e for e in manifest if e["role"] == "SEMANTIC_BINS"],
                    out_root / "sheet_semantic.png")
    _contact_sheets(out_root, [e for e in manifest if e["role"] == "LEGACY_NO_SEMANTIC_BINS"],
                    out_root / "sheet_legacy.png")
    print(json.dumps({k: summary[k] for k in
                      ("tag", "image_count", "groups", "quality_counts", "per_method")},
                     indent=1))
    return summary


def _contact_sheets(out_root: Path, entries: list[dict], out_path: Path) -> None:
    thumbs = []
    for e in entries:
        p = out_root / e["image_id"] / "05_final_overlay.png"
        if not p.exists():
            continue
        img = cv2.imread(str(p))
        img = cv2.resize(img, (480, 270))
        thumbs.append(img)
    if not thumbs:
        return
    rows = []
    for i in range(0, len(thumbs), 4):
        row = thumbs[i:i + 4]
        while len(row) < 4:
            row.append(np.zeros((270, 480, 3), np.uint8))
        rows.append(np.hstack(row))
    _save(out_path, np.vstack(rows))


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--params", default=None)
    ap.add_argument("--tag", required=True)
    ap.add_argument("--no-images", action="store_true")
    args = ap.parse_args()
    run(args)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

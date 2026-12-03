#!/usr/bin/env python3
"""Build 4x2 side-by-side figures for the three candidate generators.

Usage: python src/make_comparison.py --tag v2
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path

import cv2
import numpy as np

import detector as D

HERE = Path(__file__).resolve().parent
BASE = HERE.parent

SELECTED = [
    "ev__close_a_m",
    "ev__obs_b_m_west",
    "i1__obs_c_m_west",
    "legacy__obs_a_n_west",
]


def banner(img, text):
    out = img.copy()
    cv2.rectangle(out, (0, 0), (out.shape[1], 24), (20, 20, 20), -1)
    cv2.putText(out, text, (6, 17), cv2.FONT_HERSHEY_SIMPLEX, 0.46,
                (240, 240, 240), 1, cv2.LINE_AA)
    return out


def hsv_visual(bgr, hsv_debug):
    vis = (bgr.astype(np.float32) * 0.35).astype(np.uint8)
    mask = hsv_debug.get("hsv_mask")
    if mask is not None and mask.any():
        overlay = np.zeros_like(bgr)
        overlay[mask > 0] = (70, 220, 70)
        vis = cv2.addWeighted(vis, 1.0, overlay, 0.65, 0)
    return banner(vis, "HSV adaptive masks, modes=" +
                  (",".join(str(m) for m in hsv_debug.get("hsv_modes", [])) or "none"))


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--tag", required=True)
    args = ap.parse_args()
    params = D.load_params(BASE / "config" / f"params_{args.tag}.json")
    manifest = json.loads((BASE / "results" / args.tag / "dataset_manifest.json")
                          .read_text(encoding="utf-8"))
    by_id = {m["image_id"]: m for m in manifest}
    out_dir = BASE / "outputs" / args.tag
    out_dir.mkdir(parents=True, exist_ok=True)

    for image_id in SELECTED:
        entry = by_id[image_id]
        bgr = cv2.imread(entry["path"])
        hsv_dbg, canny_dbg = {}, {}
        D.hsv_candidates(bgr, params, hsv_dbg)
        D.canny_candidates(bgr, params, canny_dbg)
        geom, q = D.detect(bgr, "geom_rect", params)
        hsv_dets, _ = D.detect(bgr, "hsv_adaptive", params)
        canny_dets, _ = D.detect(bgr, "canny_contour", params)

        panels = [
            banner(bgr, f"original {image_id}"),
            hsv_visual(bgr, hsv_dbg),
            banner(cv2.cvtColor(canny_dbg.get("canny", np.zeros(bgr.shape[:2], np.uint8)),
                                cv2.COLOR_GRAY2BGR), "Canny edges"),
            banner(D.draw_result(bgr, q, geom, "geom_rect"), "hybrid final (CANDIDATE/UNKNOWN)"),
            banner(D.draw_result(bgr, q, hsv_dets, "hsv_adaptive"), "HSV-only candidates"),
            banner(D.draw_result(bgr, q, canny_dets, "canny_contour"), "Canny-only candidates"),
            banner(D.draw_result(bgr, q, geom, "geom_rect"), "hybrid candidates (repeat)"),
            banner(np.zeros_like(bgr), "score = heuristic, not probability"),
        ]
        panels = [cv2.resize(p, (480, 270)) for p in panels]
        sheet = np.vstack([np.hstack(panels[:4]), np.hstack(panels[4:])])
        out = BASE / "evidence" / f"compare_{image_id}.png"
        cv2.imwrite(str(out), sheet)
        print(out)


if __name__ == "__main__":
    raise SystemExit(main())

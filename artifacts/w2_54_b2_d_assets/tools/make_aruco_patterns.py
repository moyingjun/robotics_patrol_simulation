#!/usr/bin/env python3
"""Precompute the DICT_4X4_50 module patterns used by the B2-D models.

The build script deliberately does not depend on OpenCV: it reads this JSON.
Run this one-off tool in an environment with OpenCV (WSL has cv2 4.6):

    wsl -d Ubuntu-24.04 -e python3 \
        /mnt/c/.../artifacts/w2_54_b2_d_assets/tools/make_aruco_patterns.py

Pattern convention: 6x6 grid, 1 = black module, 0 = white. The 6x6 grid is the
4x4 data area plus the one-module black border. The white quiet zone is provided
by the physical plate, not by this grid.
"""
import argparse
import json
from pathlib import Path

import cv2
import cv2.aruco as a

MODULES = 6
IMAGE_SIDE = 600


def make_pattern(marker_id):
    dictionary = a.Dictionary_get(a.DICT_4X4_50)
    draw = getattr(a, "drawMarker", None) or getattr(a, "generateImageMarker")
    img = draw(dictionary, marker_id, IMAGE_SIDE, 1)
    mod = IMAGE_SIDE // MODULES
    return [[1 if img[r * mod + mod // 2, c * mod + mod // 2] < 128 else 0
             for c in range(MODULES)] for r in range(MODULES)]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default=str(Path(__file__).resolve().parents[1] / "config" / "aruco_patterns.json"))
    ap.add_argument("--first", type=int, default=0)
    ap.add_argument("--last", type=int, default=39)
    args = ap.parse_args()

    payload = {
        "dictionary": "DICT_4X4_50",
        "modules": MODULES,
        "note": "1 = black module, 0 = white; 6x6 includes the 1-module black border; plate quiet zone is separate",
        "ids": {},
    }
    for mid in range(args.first, args.last + 1):
        payload["ids"][str(mid)] = make_pattern(mid)

    out = Path(args.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps(payload, indent=1), encoding="utf-8")
    print(f"wrote {out} ids={args.first}..{args.last}")


if __name__ == "__main__":
    main()

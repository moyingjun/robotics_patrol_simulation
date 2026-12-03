#!/usr/bin/env python3
"""W2.54-B2-B — top-down map of racks, facades, slot ROIs and the five cameras."""
import json
import math
import sys
from pathlib import Path

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[3]
HERE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(HERE / 'tools'))
import roi_mapper as R  # noqa: E402

SCALE = 80
W, H = 18, 12
PAD = 40
IMG_W, IMG_H = W * SCALE + PAD * 2, H * SCALE + PAD * 2


def px(x, y):
    return int(PAD + (x + W / 2) * SCALE), int(PAD + (H / 2 - y) * SCALE)


def main():
    scene = R.SceneModel()
    img = np.full((IMG_H, IMG_W, 3), 245, np.uint8)
    # floor grid
    for gx in range(-9, 10):
        cv2.line(img, px(gx, -6), px(gx, 6), (225, 225, 225), 1)
    for gy in range(-6, 7):
        cv2.line(img, px(-9, gy), px(9, gy), (225, 225, 225), 1)
    # walls
    cv2.rectangle(img, px(-9, 6), px(9, -6), (120, 120, 120), 2)
    # racks
    for r in scene.index['racks']:
        x, y, _ = r['pose']
        _, L, _ = r['size']
        p0 = px(x - 0.5, y + L / 2)
        p1 = px(x + 0.5, y - L / 2)
        cv2.rectangle(img, p0, p1, (180, 180, 180), -1)
        cv2.rectangle(img, p0, p1, (90, 90, 90), 1)
        cv2.putText(img, r['name'].replace('w241_rack_', ''),
                    (p0[0] + 3, p1[1] - 4), cv2.FONT_HERSHEY_SIMPLEX, 0.34,
                    (50, 50, 50), 1, cv2.LINE_AA)
    # slot ROIs on the front plane (middle racks)
    for sid, s in scene.slots.items():
        f = next(x for x in scene.facades if x['facade_id'] == s['facade_id'])
        x0, y0 = s['reference_pose_world_m'][:2]
        x0 = f['origin'][0]
        p0 = px(x0 - 0.05, y0 + 0.35)
        p1 = px(x0 + 0.05, y0 - 0.35)
        cv2.rectangle(img, p0, p1, (60, 170, 60), -1)
        cv2.rectangle(img, p0, p1, (20, 90, 20), 1)
        cv2.putText(img, sid, (p0[0] + 2, p1[1] - 3), cv2.FONT_HERSHEY_SIMPLEX,
                    0.32, (255, 255, 255), 1, cv2.LINE_AA)
    # five cameras + FOV wedges
    man = json.loads((HERE / 'inputs/viewpoints.json').read_text(encoding='utf-8'))
    for i, vp in enumerate(man['viewpoints']):
        p = vp['pose_world']
        cx, cy = p['x'], p['y']
        yaw = p['yaw']
        origin = px(cx, cy)
        for sign in (-1, 1):
            a = yaw + sign * R.HFOV / 2
            end = px(cx + 6 * math.cos(a), cy + 6 * math.sin(a))
            cv2.line(img, origin, end, (0, 140, 220), 1)
        end = px(cx + 2.0 * math.cos(yaw), cy + 2.0 * math.sin(yaw))
        cv2.arrowedLine(img, origin, end, (0, 90, 200), 2, tipLength=0.25)
        cv2.circle(img, origin, 5, (0, 0, 220), -1)
        cv2.putText(img, vp['station'], (origin[0] + 8, origin[1] - 6),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.4, (0, 0, 120), 1, cv2.LINE_AA)
        cv2.putText(img, vp['target_facade'], (origin[0] + 8, origin[1] + 12),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.35, (60, 60, 60), 1, cv2.LINE_AA)
    cv2.putText(img, 'W2.54-B2-B  shelf / slot ROI mapping (top view, world frame, 80 px/m)',
                (PAD, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (20, 20, 20), 1, cv2.LINE_AA)
    cv2.putText(img, 'gray = rack body   green = catalog slot ROI on the aisle face   '
                     'orange wedge = camera FOV (1.1 rad)',
                (PAD, IMG_H - 12), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (70, 70, 70), 1, cv2.LINE_AA)
    out = HERE / 'outputs' / 'world_map.png'
    out.parent.mkdir(parents=True, exist_ok=True)
    cv2.imwrite(str(out), img)
    print(out)


if __name__ == '__main__':
    main()

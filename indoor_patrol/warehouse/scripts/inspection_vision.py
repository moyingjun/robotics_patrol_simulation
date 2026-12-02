#!/usr/bin/env python3
"""Read real image pixels: QR identity and HSV color of a calibrated label."""
import json
from pathlib import Path
import cv2
import numpy as np

ROOT = Path(__file__).resolve().parent.parent
COLORS = ('red', 'green', 'blue')


def color_from_patch(patch, minimum=.65):
    if patch.size == 0:
        return 'unknown', {}
    hsv = cv2.cvtColor(patch, cv2.COLOR_BGR2HSV)
    h, s, v = cv2.split(hsv)
    valid = (s > 100) & (v > 65)
    masks = {'red': ((h < 12) | (h > 168)) & valid,
             'green': (h >= 35) & (h <= 88) & valid,
             'blue': (h >= 92) & (h <= 135) & valid}
    ratios = {name: round(float(mask.mean()), 4) for name, mask in masks.items()}
    best = max(ratios, key=ratios.get)
    return (best if ratios[best] >= minimum else 'unknown'), ratios


def inspect_image(frame, station, policy=None, calibration=None):
    policy = policy or json.loads((ROOT / 'config/inspection_policy.json').read_text())
    calibration = calibration or json.loads((ROOT / 'config/label_calibration.json').read_text())
    if station not in policy['stations']:
        raise ValueError('Unknown inspection station')
    expected = policy['stations'][station]
    detector = cv2.QRCodeDetector()
    ok, texts, corners, _ = detector.detectAndDecodeMulti(frame)
    candidates = [(text, np.asarray(points, dtype=np.float32)) for text, points in zip(texts, corners)
                  if text] if ok and corners is not None else []
    if not candidates:
        text, points, _ = detector.detectAndDecode(frame)
        if text and points is not None:
            candidates = [(text, points.reshape(4, 2).astype(np.float32))]
    annotated = frame.copy()
    result = {'station': station, 'qr': None, 'observed_color': 'unknown',
              'expected_qr': expected['qr'], 'expected_color': expected['expected_color'],
              'expected_category': expected['category'], 'status': 'unreadable',
              'color_ratios': {}, 'decoded_qrs': [x[0] for x in candidates],
              'method': 'opencv_qr_and_hsv', 'source': 'robot_rgb_pixels',
              'image_quality': 'unreadable', 'label_count': len(candidates)}
    # Several identical or different visible labels are ambiguous: never guess.
    if len(candidates) == 1:
        text, points = candidates[0]
        result['qr'] = text
        cv2.polylines(annotated, [points.astype(np.int32)], True, (0, 220, 240), 2)
        x, y, side, _ = calibration['qr_rect']
        target = np.float32([[x, y], [x+side, y], [x+side, y+side], [x, y+side]])
        homography = cv2.getPerspectiveTransform(points, target)
        width, height = calibration['image_size']
        normalized = cv2.warpPerspective(frame, homography, (width, height))
        x0, y0, x1, y1 = calibration['patch_rect']
        # Do not classify outside-camera pixels introduced by warping.
        roi_corners = np.float32([[[x0,y0], [x1,y0], [x1,y1], [x0,y1]]])
        original_roi = cv2.perspectiveTransform(roi_corners, np.linalg.inv(homography))[0]
        inside = ((original_roi[:, 0] >= 0) & (original_roi[:, 0] < frame.shape[1]) &
                  (original_roi[:, 1] >= 0) & (original_roi[:, 1] < frame.shape[0])).all()
        if inside:
            result['observed_color'], result['color_ratios'] = color_from_patch(
                normalized[y0:y1, x0:x1], policy['minimum_color_ratio'])
            cv2.polylines(annotated, [original_roi.astype(np.int32)], True, (240, 170, 0), 2)
        if text != expected['qr']:
            result['status'] = 'identity_mismatch'
        elif result['observed_color'] == 'unknown':
            result['status'] = 'unreadable'
        elif result['observed_color'] != expected['expected_color']:
            result['status'] = 'color_mismatch'
        else:
            result['status'] = 'normal'
        if result['observed_color'] != 'unknown':
            result['image_quality'] = 'clear'
            result['observed_category'] = next((p['category'] for p in policy['stations'].values()
                if p['expected_color'] == result['observed_color']), '未登记类别')
    elif len(candidates) > 1:
        result['status'] = 'ambiguous'
    caption = f"{station}: {result['qr']} / {result['observed_color']} / {result['status']}"
    cv2.rectangle(annotated, (0, 0), (frame.shape[1], 34), (15, 27, 34), -1)
    cv2.putText(annotated, caption, (10, 23), cv2.FONT_HERSHEY_SIMPLEX, .52, (255, 255, 255), 1, cv2.LINE_AA)
    return result, annotated

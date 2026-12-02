"""Uniform full-frame scan helper for cluttered multi-QR scenes."""
import cv2
import numpy as np
import time

TILE_FRACTION = .85
TILE_OVERLAP = .25
DUPLICATE_IOU = .55


def _axis_starts(length, window, stride):
    if window >= length:
        return [0]
    starts = list(range(0, length-window+1, stride))
    last = length-window
    if not starts or starts[-1] != last:
        starts.append(last)
    return starts


def _quad_iou(a, b):
    a = np.asarray(a, np.float32).reshape(4, 2)
    b = np.asarray(b, np.float32).reshape(4, 2)
    area_a = abs(float(cv2.contourArea(a)))
    area_b = abs(float(cv2.contourArea(b)))
    if area_a <= 0 or area_b <= 0:
        return 0.0
    try:
        intersection, _ = cv2.intersectConvexConvex(a, b)
    except cv2.error:
        return 0.0
    union = area_a + area_b - float(intersection)
    return float(intersection)/union if union > 0 else 0.0


def _deduplicate(raw_candidates):
    merged = []
    duplicate_count = 0
    for candidate in raw_candidates:
        match = None
        text = candidate["decoded"]
        for current in merged:
            if _quad_iou(current["points"], candidate["points"]) < DUPLICATE_IOU:
                continue
            current_text = current["decoded"]
            # Same-geometry blank decodes are duplicate views. Conflicting
            # nonblank identities are kept so business code can flag ambiguity.
            if text == current_text or not text or not current_text:
                match = current
                break
        if match is None:
            candidate["tile_origins"] = [candidate["tile_origin"]]
            merged.append(candidate)
            continue
        duplicate_count += 1
        origins = match["tile_origins"] + [candidate["tile_origin"]]
        merged_text = match["decoded"] or text
        if abs(cv2.contourArea(candidate["points"])) > abs(
            cv2.contourArea(match["points"])
        ):
            origin = match["tile_origin"]
            match.update(candidate)
            match["tile_origin"] = origin
        match["decoded"] = merged_text
        match["tile_origins"] = origins
    return merged, duplicate_count


def decode_full_frame(frame):
    """Scan a uniform overlapping grid covering the entire source image.

    The grid is derived only from frame dimensions. It is independent of the
    calibration, ledger, expected QR values, simulator state, and ROS.
    """
    height, width = frame.shape[:2]
    tile_w = min(width, max(64, int(round(width*TILE_FRACTION))))
    tile_h = min(height, max(64, int(round(height*TILE_FRACTION))))
    step_x = max(1, int(round(tile_w*(1.0-TILE_OVERLAP))))
    step_y = max(1, int(round(tile_h*(1.0-TILE_OVERLAP))))
    xs = _axis_starts(width, tile_w, step_x)
    ys = _axis_starts(height, tile_h, step_y)
    raw = []
    tile_records = []
    detection_ms = 0.0
    decoding_ms = 0.0
    started = time.perf_counter_ns()
    # Keep the original image context as well as the overlapping windows.
    # Multi-QR detection is context-sensitive: a valid candidate can disappear
    # from every window even though the unmodified full frame decodes it.
    detector = cv2.QRCodeDetector()
    t0 = time.perf_counter_ns()
    found, points = detector.detectMulti(frame)
    t1 = time.perf_counter_ns()
    decoded, values = False, ()
    if found and points is not None:
        decoded, values, _ = detector.decodeMulti(frame, points)
    t2 = time.perf_counter_ns()
    detection_ms += (t1-t0)/1e6
    decoding_ms += (t2-t1)/1e6
    native_points = [] if points is None else list(points)
    native_values = []
    for index, quad in enumerate(native_points):
        text = str(values[index]) if decoded and index < len(values) else ""
        native_values.append(text)
        raw.append({"decoded": text, "points": np.asarray(quad, np.float32).reshape(4, 2),
                    "tile_origin": [0, 0], "tile_index": -1})
    native_audit = {"bounds_px": [0, 0, width, height],
                    "candidate_count": len(native_points), "decoded": native_values,
                    "detection_ms": (t1-t0)/1e6, "decoding_ms": (t2-t1)/1e6}
    for y0 in ys:
        for x0 in xs:
            crop = frame[y0:y0+tile_h, x0:x0+tile_w]
            detector = cv2.QRCodeDetector()
            t0 = time.perf_counter_ns()
            found, points = detector.detectMulti(crop)
            t1 = time.perf_counter_ns()
            decoded = False
            values = ()
            if found and points is not None:
                decoded, values, _ = detector.decodeMulti(crop, points)
            t2 = time.perf_counter_ns()
            detect_ms = (t1-t0)/1e6
            decode_ms = (t2-t1)/1e6
            detection_ms += detect_ms
            decoding_ms += decode_ms
            points_list = [] if points is None else list(points)
            tile_decoded = []
            for index, local in enumerate(points_list):
                text = str(values[index]) if decoded and index < len(values) else ""
                corners = np.asarray(local, np.float32).reshape(4, 2)
                corners += np.asarray([x0, y0], np.float32)
                tile_decoded.append(text)
                raw.append({
                    "decoded": text,
                    "points": corners,
                    "tile_origin": [x0, y0],
                    "tile_index": len(tile_records),
                })
            tile_records.append({
                "tile_index": len(tile_records),
                "bounds_px": [x0, y0, x0+tile_w, y0+tile_h],
                "candidate_count": len(points_list),
                "decoded": tile_decoded,
                "detection_ms": detect_ms,
                "decoding_ms": decode_ms,
            })
    merged, duplicates = _deduplicate(raw)
    candidates = [(item["decoded"], item["points"]) for item in merged]
    elapsed_ms = (time.perf_counter_ns()-started)/1e6
    audit = {
        "mode": "native_full_frame_plus_uniform_overlapping_tiles",
        "native_full_frame": native_audit,
        "tile_fraction": TILE_FRACTION,
        "tile_overlap": TILE_OVERLAP,
        "tile_count": len(tile_records),
        "raw_candidate_count": len(raw),
        "merged_candidate_count": len(merged),
        "deduplicated_count": duplicates,
        "detection_ms": detection_ms,
        "decoding_ms": decoding_ms,
        "elapsed_ms": elapsed_ms,
        "tiles": tile_records,
        "merged_candidates": [
            {
                "decoded": item["decoded"],
                "tile_origins": item["tile_origins"],
                "corners_px": np.asarray(item["points"]).tolist(),
            }
            for item in merged
        ],
    }
    return candidates, audit

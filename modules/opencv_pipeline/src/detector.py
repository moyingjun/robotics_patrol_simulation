#!/usr/bin/env python3
"""W2.54-B2-A — OpenCV warehouse tote-candidate detector (prototype).

This module contains NO ground-truth access.  Every number it emits comes from
pixels of the input image.  Ground truth is used only by eval_reference.py.

Three interchangeable candidate generators are implemented:

  hsv_adaptive   colour-only: dominant-hue discovery -> per-hue mask ->
                 morphology -> connected components -> box-shaped components.
                 No hue is hard-coded; the hue modes are found in each image.
  canny_contour  edge-only: CLAHE -> Canny -> contour hierarchy -> polygon /
                 minimum-area-rectangle geometry filter.
  geom_rect      final hybrid: union of the two candidate sets, re-measured with
                 geometric + colour-context features, scored with an explicit
                 (uncalibrated) heuristic.

All three emit the same record shape.  `heuristic_score` is a hand-built score in
[0,1]; it is NOT a calibrated probability and must never be reported as one.
Only CANDIDATE / UNKNOWN are emitted.  No occupancy, stock count or EMPTY result
is produced by this module.
"""
from __future__ import annotations

import json
import math
from pathlib import Path

import cv2
import numpy as np

# ---------------------------------------------------------------- constants --

QUALITY_LAP_BLUR = 40.0
QUALITY_DARK_MEAN = 45.0
QUALITY_BRIGHT_MEAN = 215.0
QUALITY_CLIP_LIMIT = 5.0
QUALITY_DARK_LIMIT = 25.0

CANDIDATE = "CANDIDATE"
UNKNOWN = "UNKNOWN"

METHODS = ("hsv_adaptive", "canny_contour", "geom_rect")


# ------------------------------------------------------------------ params --

DEFAULT_PARAMS = {
    "version": "v1",
    # colour discovery
    "s_min": 55,
    "v_min": 40,
    "v_max": 250,
    "hue_window": 12,
    "peak_mass_frac": 0.03,
    "peak_min_distance": 14,
    "max_hue_modes": 3,
    "hsv_close_ksize": 7,
    "hsv_open_ksize": 3,
    "hsv_min_area_px": 260,
    "hsv_merge_gap_ratio": 1.1,
    # edges
    "clahe_clip": 2.0,
    "clahe_grid": 8,
    "canny_blur_ksize": 5,
    "canny_auto_low": 0.66,
    "canny_auto_high": 1.33,
    "canny_floor_low": 30,
    "canny_floor_high": 90,
    "contour_min_area_px": 320,
    "contour_min_side_px": 12,
    "approx_eps_ratio": 0.02,
    "approx_max_vertices": 10,
    "min_rectangularity": 0.55,
    "min_extent": 0.45,
    # hybrid scoring
    "min_side_px": 16,
    "min_area_px": 300,
    "aspect_min": 0.55,
    "aspect_max": 3.60,
    "marker_dark_ratio": 0.55,
    "marker_chroma_ratio": 0.15,
    "marker_aspect_min": 0.70,
    "marker_aspect_max": 1.45,
    "flat_chroma_ratio": 0.07,
    "flat_ring_ratio": 0.08,
    "min_chroma_ratio": 0.10,
    "candidate_score": 0.55,
    "weights": {
        "chroma": 0.26,
        "ring": 0.10,
        "rectangularity": 0.14,
        "extent": 0.10,
        "edge": 0.12,
        "aspect": 0.12,
        "size": 0.10,
        "not_black": 0.06,
    },
    "weights_by_method": {
        "hsv_adaptive": {
            "chroma": 0.38, "ring": 0.08, "rectangularity": 0.18,
            "extent": 0.10, "aspect": 0.12, "size": 0.14,
        },
        "canny_contour": {
            "rectangularity": 0.22, "extent": 0.16, "edge": 0.18,
            "aspect": 0.18, "size": 0.16, "not_black": 0.10,
        },
    },
    "nms_iou": 0.45,
    "nms_containment": 0.80,
}


def load_params(path: str | Path | None) -> dict:
    params = json.loads(json.dumps(DEFAULT_PARAMS))  # deep copy
    if path:
        user = json.loads(Path(path).read_text(encoding="utf-8"))
        _deep_update(params, user)
    return params


def _deep_update(base: dict, extra: dict) -> None:
    for k, v in extra.items():
        if isinstance(v, dict) and isinstance(base.get(k), dict):
            _deep_update(base[k], v)
        else:
            base[k] = v


# ----------------------------------------------------------------- quality --

def image_quality(bgr: np.ndarray) -> dict:
    """Frame-level quality gate (thresholds inherited from W2.50 perception.py)."""
    gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
    lap = float(cv2.Laplacian(gray, cv2.CV_64F).var())
    mean = float(gray.mean())
    clipped = float((gray >= 250).mean() * 100.0)
    dark = float((gray <= 25).mean() * 100.0)
    reasons = []
    if lap < QUALITY_LAP_BLUR:
        reasons.append(f"blur(laplacian={lap:.1f}<{QUALITY_LAP_BLUR:.0f})")
    if mean < QUALITY_DARK_MEAN:
        reasons.append(f"dark(mean={mean:.1f}<{QUALITY_DARK_MEAN:.0f})")
    if mean > QUALITY_BRIGHT_MEAN:
        reasons.append(f"overexposed(mean={mean:.1f}>{QUALITY_BRIGHT_MEAN:.0f})")
    if clipped > QUALITY_CLIP_LIMIT:
        reasons.append(f"clipped({clipped:.1f}%>{QUALITY_CLIP_LIMIT:.0f})")
    if dark > QUALITY_DARK_LIMIT:
        reasons.append(f"underexposed({dark:.1f}%>{QUALITY_DARK_LIMIT:.0f})")
    return {
        "status": "OK" if not reasons else "LOW_QUALITY",
        "reasons": reasons,
        "laplacian_var": round(lap, 2),
        "mean_brightness": round(mean, 2),
        "clipped_pct": round(clipped, 2),
        "dark_pct": round(dark, 2),
    }


# ------------------------------------------------------- shared image masks --

def _chroma_mask(hsv: np.ndarray, p: dict) -> np.ndarray:
    h, s, v = cv2.split(hsv)
    return (((s >= p["s_min"]) & (v >= p["v_min"]) & (v <= p["v_max"]))
            .astype(np.uint8) * 255)


def _canny_edges(bgr: np.ndarray, p: dict) -> np.ndarray:
    gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
    clahe = cv2.createCLAHE(clipLimit=float(p["clahe_clip"]),
                            tileGridSize=(int(p["clahe_grid"]), int(p["clahe_grid"])))
    eq = clahe.apply(gray)
    k = int(p["canny_blur_ksize"]) | 1
    blur = cv2.GaussianBlur(eq, (k, k), 0)
    med = float(np.median(blur))
    lo = int(max(p["canny_floor_low"], p["canny_auto_low"] * med))
    hi = int(min(255, max(p["canny_floor_high"], p["canny_auto_high"] * med)))
    return cv2.Canny(blur, lo, hi)


# ---------------------------------------------------------- colour method --

def _hue_modes(hsv: np.ndarray, p: dict) -> list[int]:
    """Find dominant hue modes without assuming any specific colour."""
    h, s, v = cv2.split(hsv)
    m = (s >= p["s_min"]) & (v >= p["v_min"]) & (v <= p["v_max"])
    if int(m.sum()) < 200:
        return []
    hist = np.bincount(h[m].ravel(), weights=(s[m].astype(np.float32) / 255.0),
                       minlength=180).astype(np.float64)
    kernel = np.array([1, 2, 3, 2, 1], dtype=np.float64)
    kernel /= kernel.sum()
    padded = np.concatenate([hist[-3:], hist, hist[:3]])
    smooth = np.convolve(padded, kernel, mode="same")[3:183]
    total = float(smooth.sum())
    if total <= 0:
        return []
    candidates = []
    for i in range(180):
        if smooth[i] <= smooth[(i - 1) % 180] or smooth[i] < smooth[(i + 1) % 180]:
            continue
        if smooth[i] < p["peak_mass_frac"] * total:
            continue
        candidates.append((float(smooth[i]), i))
    candidates.sort(reverse=True)
    modes: list[int] = []
    for _, i in candidates:
        if all(min(abs(i - j), 180 - abs(i - j)) >= p["peak_min_distance"] for j in modes):
            modes.append(i)
        if len(modes) >= p["max_hue_modes"]:
            break
    return sorted(modes)


def _hue_range_mask(hsv: np.ndarray, centre: int, window: int, p: dict) -> np.ndarray:
    h, s, v = cv2.split(hsv)
    base = ((s >= p["s_min"]) & (v >= p["v_min"]) & (v <= p["v_max"]))
    lo, hi = centre - window, centre + window
    if lo < 0:
        hue = ((h >= (lo + 180)) | (h <= hi))
    elif hi >= 180:
        hue = ((h >= lo) | (h <= (hi - 180)))
    else:
        hue = ((h >= lo) & (h <= hi))
    return (base & hue).astype(np.uint8) * 255


def _merge_nearby_rects(rects: list[dict], p: dict) -> list[dict]:
    """Merge left/right colour strips of one tote split by its dark marker plate."""
    changed = True
    while changed:
        changed = False
        out: list[dict] = []
        used = [False] * len(rects)
        for i, a in enumerate(rects):
            if used[i]:
                continue
            ax1, ay1, ax2, ay2 = a["bbox"]
            for j in range(i + 1, len(rects)):
                if used[j]:
                    continue
                bx1, by1, bx2, by2 = rects[j]["bbox"]
                oy = max(0, min(ay2, by2) - max(ay1, by1))
                min_h = max(1, min(ay2 - ay1, by2 - by1))
                if oy / min_h < 0.55:
                    continue
                gap = max(bx1 - ax2, ax1 - bx2)
                max_h = max(ay2 - ay1, by2 - by1)
                if gap > p["hsv_merge_gap_ratio"] * max_h:
                    continue
                h_ratio = max(ay2 - ay1, by2 - by1) / min_h
                if h_ratio > 1.7:
                    continue
                merged = [min(ax1, bx1), min(ay1, by1), max(ax2, bx2), max(ay2, by2)]
                a = {**a, "bbox": merged,
                     "source_modes": sorted(set(a["source_modes"] + rects[j]["source_modes"]))}
                used[j] = True
                changed = True
            out.append(a)
        rects = out
    return rects


def hsv_candidates(bgr: np.ndarray, params: dict, debug: dict | None = None) -> list[dict]:
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    modes = _hue_modes(hsv, params)
    k_close = int(params["hsv_close_ksize"]) | 1
    k_open = int(params["hsv_open_ksize"]) | 1
    kernel_close = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (k_close, k_close))
    kernel_open = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (k_open, k_open))
    rects: list[dict] = []
    union = np.zeros(bgr.shape[:2], np.uint8)
    per_mode = {}
    for mode in modes:
        mask = _hue_range_mask(hsv, mode, int(params["hue_window"]), params)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel_close)
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel_open)
        union = cv2.bitwise_or(union, mask)
        n, labels, stats, _ = cv2.connectedComponentsWithStats(mask, connectivity=8)
        for i in range(1, n):
            area = int(stats[i, cv2.CC_STAT_AREA])
            if area < params["hsv_min_area_px"]:
                continue
            comp = (labels == i).astype(np.uint8) * 255
            contours, _ = cv2.findContours(comp, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            if not contours:
                continue
            cnt = max(contours, key=cv2.contourArea)
            if cv2.contourArea(cnt) < params["hsv_min_area_px"]:
                continue
            x, y, w, h = cv2.boundingRect(cnt)
            rects.append({
                "bbox": [int(x), int(y), int(x + w), int(y + h)],
                "contour": cnt.reshape(-1, 2).astype(float).round(1).tolist(),
                "source": "hsv_adaptive",
                "source_modes": [int(mode)],
                "component_area": float(area),
            })
        per_mode[str(mode)] = int((mask > 0).sum())
    rects = _merge_nearby_rects(rects, params)
    if debug is not None:
        debug["hsv_modes"] = modes
        debug["hsv_mask"] = union
        debug["hsv_mode_pixels"] = per_mode
    return rects


# ------------------------------------------------------------ edge method --

def _signed_area(cnt: np.ndarray) -> float:
    return float(cv2.contourArea(cnt))


def canny_candidates(bgr: np.ndarray, params: dict, debug: dict | None = None) -> list[dict]:
    edges = _canny_edges(bgr, params)
    contours, _ = cv2.findContours(edges, cv2.RETR_LIST, cv2.CHAIN_APPROX_SIMPLE)
    raw: list[dict] = []
    for cnt in contours:
        area = _signed_area(cnt)
        if area < params["contour_min_area_px"]:
            continue
        peri = cv2.arcLength(cnt, True)
        if peri < 40:
            continue
        approx = cv2.approxPolyDP(cnt, params["approx_eps_ratio"] * peri, True)
        if not (4 <= len(approx) <= params["approx_max_vertices"]):
            continue
        if not cv2.isContourConvex(approx) and len(approx) > 4:
            # allow mildly non-convex silhouettes but demand a rectangle fit
            pass
        (cx, cy), (w, h), angle = cv2.minAreaRect(cnt)
        if w < 1 or h < 1:
            continue
        short, long = sorted((w, h))
        if short < params["contour_min_side_px"]:
            continue
        rect_area = w * h
        rectangularity = area / rect_area if rect_area > 0 else 0.0
        extent = area / (cv2.boundingRect(cnt)[2] * cv2.boundingRect(cnt)[3] + 1e-9)
        hull_area = cv2.contourArea(cv2.convexHull(cnt))
        solidity = area / hull_area if hull_area > 0 else 0.0
        if rectangularity < params["min_rectangularity"]:
            continue
        if extent < params["min_extent"]:
            continue
        x, y, bw, bh = cv2.boundingRect(cnt)
        raw.append({
            "bbox": [int(x), int(y), int(x + bw), int(y + bh)],
            "contour": approx.reshape(-1, 2).astype(float).round(1).tolist(),
            "source": "canny_contour",
            "component_area": float(area),
            "rectangularity": round(float(rectangularity), 4),
            "extent": round(float(extent), 4),
            "solidity": round(float(solidity), 4),
            "aspect_raw": round(float(long / short), 3),
            "angle_deg": round(float(angle), 2),
        })
    # suppress contours nested inside a larger accepted contour
    raw.sort(key=lambda r: (r["bbox"][2] - r["bbox"][0]) * (r["bbox"][3] - r["bbox"][1]),
             reverse=True)
    kept: list[dict] = []
    for r in raw:
        x1, y1, x2, y2 = r["bbox"]
        area = (x2 - x1) * (y2 - y1)
        nested = False
        for k in kept:
            kx1, ky1, kx2, ky2 = k["bbox"]
            iw = max(0, min(x2, kx2) - max(x1, kx1))
            ih = max(0, min(y2, ky2) - max(y1, ky1))
            inter = iw * ih
            if inter / max(1, area) > 0.85:
                nested = True
                break
        if not nested:
            kept.append(r)
    if debug is not None:
        debug["canny"] = edges
        debug["canny_raw_count"] = len(raw)
    return kept


# -------------------------------------------------------------- features --

def _rotated_box_mask(shape, center, size, angle) -> np.ndarray:
    box = cv2.boxPoints((center, size, angle))
    mask = np.zeros(shape, np.uint8)
    cv2.fillPoly(mask, [box.astype(np.int32)], 255)
    return mask


def candidate_features(bgr: np.ndarray, contour: np.ndarray, params: dict,
                       chroma: np.ndarray, edges: np.ndarray) -> dict:
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    h, s, v = cv2.split(hsv)
    x, y, w, hgt = cv2.boundingRect(contour)
    x1, y1, x2, y2 = x, y, x + w, y + hgt
    H, W = bgr.shape[:2]
    x1c, y1c, x2c, y2c = max(0, x1), max(0, y1), min(W, x2), min(H, y2)

    (cx, cy), (rw, rh), angle = cv2.minAreaRect(contour)
    rw = max(rw, 1.0)
    rh = max(rh, 1.0)
    inside = _rotated_box_mask((H, W), (cx, cy), (rw, rh), angle) > 0
    if inside.sum() == 0:
        inside = np.zeros((H, W), bool)
        inside[y1c:y2c, x1c:x2c] = True

    # half-size ring around the rotated box (local context)
    pad = int(round(0.28 * max(rw, rh)))
    ring = _rotated_box_mask((H, W), (cx, cy), (rw + 2 * pad, rh + 2 * pad), angle) > 0
    ring &= ~inside

    chroma_in = float((chroma[inside] > 0).mean()) if inside.any() else 0.0
    chroma_ring = float((chroma[ring] > 0).mean()) if ring.any() else 0.0
    dark_ratio = float((v[inside] < 50).mean()) if inside.any() else 0.0
    bright_ratio = float((v[inside] > 235).mean()) if inside.any() else 0.0

    # edge support: fraction of the rotated-rect perimeter covered by edge pixels
    peri_mask = _rotated_box_mask((H, W), (cx, cy), (rw, rh), angle)
    peri_mask = cv2.morphologyEx(peri_mask, cv2.MORPH_GRADIENT,
                                 np.ones((3, 3), np.uint8))
    per = peri_mask > 0
    edge_near = cv2.dilate(edges, np.ones((3, 3), np.uint8)) > 0
    edge_support = float(edge_near[per].mean()) if per.any() else 0.0

    area = float(cv2.contourArea(contour))
    rect_area = rw * rh
    rectangularity = area / rect_area if rect_area > 0 else 0.0
    extent = area / (w * hgt) if w * hgt > 0 else 0.0
    hull = cv2.convexHull(contour)
    hull_area = float(cv2.contourArea(hull))
    solidity = area / hull_area if hull_area > 0 else 0.0
    short, long = sorted((rw, rh))
    aspect = long / short if short > 0 else 99.0

    # dominant hue inside the candidate (metadata only, never a class rule)
    hue_vals = h[inside & (chroma > 0)]
    dominant_hue = int(np.median(hue_vals)) if hue_vals.size else None

    touches_border = (x1 <= 1 or y1 <= 1 or x2 >= W - 1 or y2 >= H - 1)
    return {
        "bbox": [int(x1), int(y1), int(x2), int(y2)],
        "rotated_rect": {
            "center": [round(float(cx), 2), round(float(cy), 2)],
            "size": [round(float(rw), 2), round(float(rh), 2)],
            "angle_deg": round(float(angle), 2),
        },
        "area_px": round(area, 1),
        "width_px": int(w), "height_px": int(hgt),
        "aspect_ratio": round(float(aspect), 3),
        "rectangularity": round(float(rectangularity), 4),
        "extent": round(float(extent), 4),
        "solidity": round(float(solidity), 4),
        "chroma_ratio": round(chroma_in, 4),
        "chroma_ring_ratio": round(chroma_ring, 4),
        "dark_ratio": round(dark_ratio, 4),
        "bright_ratio": round(bright_ratio, 4),
        "edge_support": round(edge_support, 4),
        "dominant_hue_opencv": dominant_hue,
        "touches_border": bool(touches_border),
    }


def _clip01(x: float) -> float:
    return float(min(1.0, max(0.0, x)))


def _taper(x: float, lo: float, hi: float) -> float:
    if x < lo or x > hi:
        return 0.0
    return 1.0


def score_features(f: dict, p: dict, method: str = "geom_rect") -> tuple[float, dict]:
    w = p.get("weights_by_method", {}).get(method) or p["weights"]
    chroma_score = _clip01(f["chroma_ratio"] / 0.35)
    ring_score = _clip01(f["chroma_ring_ratio"] / 0.15)
    rect_score = _clip01((f["rectangularity"] - 0.50) / 0.40)
    extent_score = _clip01((f["extent"] - 0.50) / 0.40)
    edge_score = _clip01(f["edge_support"] / 0.60)
    aspect = f["aspect_ratio"]
    if 0.80 <= aspect <= 3.00:
        aspect_score = 1.0
    elif 0.60 <= aspect < 0.80:
        aspect_score = (aspect - 0.60) / 0.20
    elif 3.00 < aspect <= 3.60:
        aspect_score = (3.60 - aspect) / 0.60
    else:
        aspect_score = 0.0
    side = math.sqrt(max(1.0, f["area_px"]))
    if 30 <= side <= 420:
        size_score = 1.0
    elif 18 <= side < 30:
        size_score = (side - 18) / 12.0
    elif 420 < side <= 650:
        size_score = (650 - side) / 230.0
    else:
        size_score = 0.0
    not_black = 1.0 - _clip01((f["dark_ratio"] - 0.35) / 0.45)
    parts = {
        "chroma": chroma_score,
        "ring": ring_score,
        "rectangularity": rect_score,
        "extent": extent_score,
        "edge": edge_score,
        "aspect": aspect_score,
        "size": size_score,
        "not_black": not_black,
    }
    score = sum(w[k] * parts[k] for k in w) / sum(w.values())
    if f["touches_border"]:
        score *= 0.94
    return float(score), {k: round(v, 4) for k, v in parts.items()}


def classify(f: dict, score: float, p: dict,
             method: str = "geom_rect") -> tuple[str, str | None]:
    aspect = f["aspect_ratio"]
    if method in ("geom_rect", "hsv_adaptive"):
        marker_like = (
            f["dark_ratio"] >= p["marker_dark_ratio"]
            and f["chroma_ratio"] < p["marker_chroma_ratio"]
            and p["marker_aspect_min"] <= aspect <= p["marker_aspect_max"]
        )
        if marker_like:
            return UNKNOWN, "marker_or_placard_like"
        if (f["chroma_ratio"] < p["flat_chroma_ratio"]
                and f["chroma_ring_ratio"] < p["flat_ring_ratio"]):
            return UNKNOWN, "flat_low_chroma_region"
        if f["chroma_ratio"] < p["min_chroma_ratio"]:
            return UNKNOWN, "no_colour_evidence"
    # geometry gates apply to every method
    if not (p["aspect_min"] <= aspect <= p["aspect_max"]):
        return UNKNOWN, "implausible_aspect"
    if f["width_px"] < p["min_side_px"] or f["height_px"] < p["min_side_px"]:
        return UNKNOWN, "too_small"
    if f["area_px"] < p["min_area_px"]:
        return UNKNOWN, "too_small"
    if score < p["candidate_score"]:
        return UNKNOWN, "weak_score"
    return CANDIDATE, None


# ---------------------------------------------------------------- hybrid --

def _iou(a, b) -> float:
    ax1, ay1, ax2, ay2 = a
    bx1, by1, bx2, by2 = b
    iw = max(0, min(ax2, bx2) - max(ax1, bx1))
    ih = max(0, min(ay2, by2) - max(ay1, by1))
    inter = iw * ih
    ua = max(1, (ax2 - ax1) * (ay2 - ay1) + (bx2 - bx1) * (by2 - by1) - inter)
    return inter / ua


def _containment(inner, outer) -> float:
    ix1, iy1, ix2, iy2 = inner
    ox1, oy1, ox2, oy2 = outer
    iw = max(0, min(ix2, ox2) - max(ix1, ox1))
    ih = max(0, min(iy2, oy2) - max(iy1, oy1))
    inter = iw * ih
    return inter / max(1, (ix2 - ix1) * (iy2 - iy1))


def _nms(cands: list[dict], p: dict) -> list[dict]:
    cands = sorted(cands, key=lambda c: c["heuristic_score"], reverse=True)
    kept: list[dict] = []
    for c in cands:
        drop = False
        for k in kept:
            if _iou(c["bbox_xyxy"], k["bbox_xyxy"]) >= p["nms_iou"]:
                drop = True
                break
            if _containment(c["bbox_xyxy"], k["bbox_xyxy"]) >= p["nms_containment"]:
                drop = True
                break
        if not drop:
            kept.append(c)
    return kept


def geom_candidates(bgr: np.ndarray, params: dict, debug: dict | None = None) -> list[dict]:
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    chroma = _chroma_mask(hsv, params)
    edges = _canny_edges(bgr, params)

    seeds: list[dict] = []
    seeds.extend(hsv_candidates(bgr, params, debug))
    seeds.extend(canny_candidates(bgr, params, debug))

    scored: list[dict] = []
    for seed in seeds:
        cnt = np.asarray(seed["contour"], dtype=np.float32).reshape(-1, 1, 2)
        if len(cnt) < 3:
            continue
        f = candidate_features(bgr, cnt, params, chroma, edges)
        score, parts = score_features(f, params, "geom_rect")
        cls, reason = classify(f, score, params, "geom_rect")
        scored.append({
            "bbox_xyxy": f["bbox"],
            "contour": seed["contour"],
            "candidate_class": cls,
            "detection_method": "geom_rect",
            "heuristic_score": round(score, 4),
            "score_calibrated": False,
            "heuristic_parts": parts,
            "features": f,
            "reject_reason": reason,
        })
    scored = _nms(scored, params)

    if debug is not None:
        debug["geom"] = scored
    # final candidate ordering is left-to-right, top-to-bottom for stable IDs
    scored.sort(key=lambda c: (c["bbox_xyxy"][1] // 40, c["bbox_xyxy"][0]))
    return scored


# --------------------------------------------------------------- public --

def detect(bgr: np.ndarray, method: str = "geom_rect", params: dict | None = None,
           debug: dict | None = None) -> tuple[list[dict], dict]:
    params = params or DEFAULT_PARAMS
    quality = image_quality(bgr)
    if method == "hsv_adaptive":
        seeds = hsv_candidates(bgr, params, debug)
        hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
        chroma = _chroma_mask(hsv, params)
        edges = _canny_edges(bgr, params)
        out = []
        for s in seeds:
            cnt = np.asarray(s["contour"], dtype=np.float32).reshape(-1, 1, 2)
            f = candidate_features(bgr, cnt, params, chroma, edges)
            score, parts = score_features(f, params, "hsv_adaptive")
            cls, reason = classify(f, score, params, "hsv_adaptive")
            out.append({
                "bbox_xyxy": f["bbox"], "contour": s["contour"],
                "candidate_class": cls, "detection_method": "hsv_adaptive",
                "heuristic_score": round(score, 4), "score_calibrated": False,
                "heuristic_parts": parts, "features": f, "reject_reason": reason,
            })
    elif method == "canny_contour":
        seeds = canny_candidates(bgr, params, debug)
        hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
        chroma = _chroma_mask(hsv, params)
        edges = _canny_edges(bgr, params)
        out = []
        for s in seeds:
            cnt = np.asarray(s["contour"], dtype=np.float32).reshape(-1, 1, 2)
            f = candidate_features(bgr, cnt, params, chroma, edges)
            score, parts = score_features(f, params, "canny_contour")
            cls, reason = classify(f, score, params, "canny_contour")
            out.append({
                "bbox_xyxy": f["bbox"], "contour": s["contour"],
                "candidate_class": cls, "detection_method": "canny_contour",
                "heuristic_score": round(score, 4), "score_calibrated": False,
                "heuristic_parts": parts, "features": f, "reject_reason": reason,
            })
    elif method == "geom_rect":
        out = geom_candidates(bgr, params, debug)
    else:
        raise ValueError(f"unknown method {method!r}")
    out.sort(key=lambda c: (c["bbox_xyxy"][1] // 40, c["bbox_xyxy"][0]))
    return out, quality


# ------------------------------------------------------------ visualise --

_COLORS = {CANDIDATE: (70, 200, 70), UNKNOWN: (60, 60, 230)}


def draw_result(bgr: np.ndarray, quality: dict, dets: list[dict], method: str) -> np.ndarray:
    img = bgr.copy()
    for d in dets:
        x1, y1, x2, y2 = d["bbox_xyxy"]
        color = _COLORS[d["candidate_class"]]
        thick = 2 if d["candidate_class"] == CANDIDATE else 1
        cv2.rectangle(img, (x1, y1), (x2, y2), color, thick)
        label = f"{d['candidate_class'][:4]} {d['heuristic_score']:.2f}"
        if d["reject_reason"]:
            label += f" {d['reject_reason']}"
        ty = max(14, y1 - 5)
        cv2.putText(img, label, (x1, ty), cv2.FONT_HERSHEY_SIMPLEX, 0.42,
                    (0, 0, 0), 3, cv2.LINE_AA)
        cv2.putText(img, label, (x1, ty), cv2.FONT_HERSHEY_SIMPLEX, 0.42,
                    color, 1, cv2.LINE_AA)
    banner = (f"{method}  quality={quality['status']}  "
              f"candidates={sum(1 for d in dets if d['candidate_class'] == CANDIDATE)}  "
              f"unknown={sum(1 for d in dets if d['candidate_class'] == UNKNOWN)}")
    cv2.rectangle(img, (0, 0), (img.shape[1], 26), (30, 30, 30), -1)
    cv2.putText(img, banner, (8, 18), cv2.FONT_HERSHEY_SIMPLEX, 0.52,
                (240, 240, 240), 1, cv2.LINE_AA)
    return img

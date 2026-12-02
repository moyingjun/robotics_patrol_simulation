#!/usr/bin/env python3
"""Inspect a calibrated 2x4 cabinet from image pixels and an independent plan.

This module deliberately has no file, ROS or simulator access.  ``calibration``
describes image geometry, not the contents of the cabinet.  ``expected_cells``
is the approved business plan.  The observed values always come from ``frame``.
"""
from collections import Counter
import math

import cv2
import numpy as np


CELL_IDS = tuple(f'r{row}c{column}' for row in (1, 2) for column in (1, 2, 3, 4))
COLORS = ('red', 'yellow', 'blue', 'green')
STATES = (*COLORS, 'empty', 'unknown')


def _validate(expected, calibration):
    if set(expected) != set(CELL_IDS) or any(value not in (*COLORS, 'empty') for value in expected.values()):
        raise ValueError('Plan must contain r1c1..r2c4, each a known color or empty')
    size = calibration.get('image_size', ())
    if len(size) != 2 or any(isinstance(v, bool) or not isinstance(v, int) or v < 1 for v in size):
        raise ValueError('Calibration image_size must contain two positive integers')
    qr = calibration.get('qr_rect', ())
    if len(qr) != 4 or any(not isinstance(v, (int, float)) or not math.isfinite(v) for v in qr):
        raise ValueError('Calibration qr_rect is [x, y, width, height] of the inner QR code')
    if qr[2] <= 0 or qr[3] <= 0:
        raise ValueError('QR dimensions must be positive')
    cells = calibration.get('cells', {})
    if set(cells) != set(CELL_IDS):
        raise ValueError('Calibration must define exactly eight cell ROIs')
    for rect in cells.values():
        if (len(rect) != 4 or any(not isinstance(v, (int, float)) or not math.isfinite(v) for v in rect)
                or not 0 <= rect[0] < rect[2] <= size[0] or not 0 <= rect[1] < rect[3] <= size[1]):
            raise ValueError('Cell ROIs must be inside the calibrated image')


def classify_cell(patch, calibration):
    """Return a color, a positively matched empty background, or unknown.

    Merely failing a color test never means empty.  Empty requires sufficient
    pixels matching an explicitly calibrated empty background.  New cabinet
    boards require checkerboard texture; the bright-background mode remains
    only for older calibrations.  A failed color test alone never proves empty.
    """
    if patch is None or patch.size == 0:
        return 'unknown', {}, 'no_pixels'
    hsv = cv2.cvtColor(patch, cv2.COLOR_BGR2HSV)
    h, s, v = cv2.split(hsv)
    saturated = (s >= calibration.get('minimum_saturation', 85)) & (v >= calibration.get('minimum_value', 55))
    masks = {
        'red': ((h < 12) | (h > 168)) & saturated,
        'yellow': (h >= 17) & (h <= 34) & saturated,
        'blue': (h >= 92) & (h <= 135) & saturated,
        'green': (h >= 35) & (h <= 88) & saturated,
    }
    ratios = {name: round(float(mask.mean()), 4) for name, mask in masks.items()}
    best = max(ratios, key=ratios.get)
    if ratios[best] >= calibration.get('minimum_color_ratio', .65):
        return best, ratios, 'color_threshold'
    pattern = calibration.get('empty_pattern')
    if pattern is not None:
        # A flat white/gray cover is not evidence of an empty shelf.  New scene
        # boards have a fixed gray/white checkerboard at empty cells.  Pearson
        # correlation is invariant to uniform illumination gain/offset; a
        # minimum texture contrast rejects flat covers and severely blurred ROIs.
        if not isinstance(pattern, dict):
            raise ValueError('empty_pattern must be a calibration object')
        tile = pattern.get('tile_px', 20)
        shift = pattern.get('maximum_shift_px', 4)
        rect = calibration.get('_cell_rect')
        if (isinstance(tile, bool) or not isinstance(tile, int) or tile < 2 or
                isinstance(shift, bool) or not isinstance(shift, int) or not 0 <= shift <= 20):
            raise ValueError('Invalid empty pattern geometry')
        if rect is None or len(rect) != 4:
            return 'unknown', ratios, 'empty_pattern_geometry_unavailable'
        # Sample the cell interior only.  The projected rectangle is derived by
        # extrapolating the QR homography, so at the far cells it can run a few
        # pixels past the printed board and pick up the dark cabinet frame.  A
        # thin border band is pure contamination: it lowers the checkerboard
        # correlation for genuinely empty cells without adding any evidence.
        # The inset removes that band; every guard below (contrast, saturation,
        # correlation threshold) is unchanged, so this cannot turn a flat cover
        # or a stocked cell into "empty".
        inset = calibration.get('empty_pattern_inset_ratio', .12)
        if (isinstance(inset, bool) or not isinstance(inset, (int, float)) or
                not 0 <= float(inset) < .35):
            raise ValueError('empty_pattern_inset_ratio must be within 0..0.35')
        x0, y0, x1, y1 = (int(value) for value in rect)
        margin_x = int(round((x1-x0)*float(inset)))
        margin_y = int(round((y1-y0)*float(inset)))
        inner = patch[margin_y:patch.shape[0]-margin_y, margin_x:patch.shape[1]-margin_x]
        if inner.size == 0:
            return 'unknown', ratios, 'empty_pattern_geometry_unavailable'
        inner_rect = (x0+margin_x, y0+margin_y, x1-margin_x, y1-margin_y)
        inner_saturation = cv2.cvtColor(inner, cv2.COLOR_BGR2HSV)[:, :, 1]
        low_saturation = float((inner_saturation <= calibration.get('maximum_empty_saturation', 45)).mean())
        gray = cv2.cvtColor(inner, cv2.COLOR_BGR2GRAY).astype(np.float32)
        std = float(gray.std())
        ratios.update(empty_pattern_std=round(std, 4), low_saturation=round(low_saturation, 4),
                      empty_pattern_inset_ratio=round(float(inset), 3))
        if low_saturation < pattern.get('minimum_low_saturation_ratio', .85):
            return 'unknown', ratios, 'empty_pattern_saturation_mismatch'
        if std < pattern.get('minimum_std', 12):
            return 'unknown', ratios, 'empty_pattern_not_visible'
        observed = gray-gray.mean()
        observed_norm = float(np.sqrt(np.sum(observed*observed)))
        yy, xx = np.indices(gray.shape)
        xx, yy = xx+int(inner_rect[0]), yy+int(inner_rect[1])
        correlation = 0.
        for dy in range(-shift, shift+1):
            for dx in range(-shift, shift+1):
                template = (((xx+dx)//tile+(yy+dy)//tile) % 2).astype(np.float32)
                template -= template.mean()
                denominator = observed_norm*float(np.sqrt(np.sum(template*template)))
                if denominator:
                    score = abs(float(np.sum(observed*template))/denominator)
                    correlation = max(correlation, min(1., score))
        ratios['empty_pattern_correlation'] = round(correlation, 4)
        if correlation >= pattern.get('minimum_correlation', .65):
            return 'empty', ratios, 'calibrated_empty_pattern'
        # No fall-through to the old bright-background test when a pattern is
        # configured: missing texture is unknown, even if the ROI looks white.
        return 'unknown', ratios, 'empty_pattern_mismatch'
    # RGB is explicitly named in the public calibration; OpenCV pixels are BGR.
    background = np.asarray(calibration.get('empty_rgb', [245, 245, 245]), dtype=np.float32)[::-1]
    if background.shape != (3,) or not np.isfinite(background).all():
        raise ValueError('empty_rgb must contain three finite RGB components')
    tolerance = calibration.get('empty_tolerance', 35)
    empty_mask = (np.max(np.abs(patch.astype(np.float32)-background), axis=2) <= tolerance)
    empty_mask &= (s <= calibration.get('maximum_empty_saturation', 45))
    empty_mask &= (v >= calibration.get('minimum_empty_value', 185))
    ratios['empty'] = round(float(empty_mask.mean()), 4)
    if ratios['empty'] >= calibration.get('minimum_empty_ratio', .85):
        return 'empty', ratios, 'calibrated_empty_background'
    return 'unknown', ratios, 'no_reliable_class'


def _decode(frame):
    detector = cv2.QRCodeDetector()
    ok, values, corners, _ = detector.detectAndDecodeMulti(frame)
    candidates = [(value, np.asarray(points, np.float32)) for value, points in zip(values, corners)
                  if value] if ok and corners is not None else []
    if not candidates:
        value, points, _ = detector.detectAndDecode(frame)
        if value and points is not None:
            candidates = [(value, points.reshape(4, 2).astype(np.float32))]
    return candidates


def _geometry_classes(frame, points, calibration):
    """Measure candidate geometry using pixels only, without a business plan."""
    classes = {key:'unknown' for key in CELL_IDS}
    x,y,w,h = calibration['qr_rect']
    target = np.float32([[x,y],[x+w,y],[x+w,y+h],[x,y+h]])
    try:
        matrix = cv2.getPerspectiveTransform(points,target)
        inverse = np.linalg.inv(matrix)
        normalized = cv2.warpPerspective(frame,matrix,tuple(calibration['image_size']))
        for key,(x0,y0,x1,y1) in calibration['cells'].items():
            rect = np.float32([[[x0,y0],[x1,y0],[x1,y1],[x0,y1]]])
            original = cv2.perspectiveTransform(rect,inverse)[0]
            if (not np.isfinite(original).all() or not
                    ((original[:,0]>=0)&(original[:,0]<frame.shape[1])&
                     (original[:,1]>=0)&(original[:,1]<frame.shape[0])).all() or
                    abs(cv2.contourArea(original)) < calibration.get('minimum_cell_area_px',144)):
                continue
            local = {**calibration,'_cell_rect':[int(x0),int(y0),int(x1),int(y1)]}
            classes[key] = classify_cell(normalized[int(y0):int(y1),int(x0):int(x1)],local)[0]
    except (cv2.error,np.linalg.LinAlgError):
        pass
    return classes


def _refine_qr_corners(frame, points, calibration, enabled=True, expected_qr=None):
    """Refine only local image edges; never optimize against plan or classes.

    A one-pixel QR corner error can grow into a large far-cell homography
    error.  A fixed 3px search radius improves localization without widening
    any color/empty threshold.  Reject large shifts or distorted quadrilaterals.
    """
    original = np.asarray(points, dtype=np.float32).reshape(4, 2)
    audit = {'method':'opencv_cornerSubPix', 'window_radius_px':3,
             'maximum_allowed_displacement_px':2.0, 'accepted':False,
             'raw_corners':original.tolist(), 'used_corners':original.tolist()}
    if not enabled:
        audit['reason'] = 'disabled_for_comparison'
        return original, audit
    if not ((original[:,0] >= 4) & (original[:,0] < frame.shape[1]-4) &
            (original[:,1] >= 4) & (original[:,1] < frame.shape[0]-4)).all():
        audit['reason'] = 'qr_too_close_to_image_boundary'
        return original, audit
    try:
        refined = cv2.cornerSubPix(cv2.cvtColor(frame,cv2.COLOR_BGR2GRAY), original.copy(),
            (3,3), (-1,-1), (cv2.TERM_CRITERIA_EPS+cv2.TERM_CRITERIA_MAX_ITER,40,.01))
        displacement = np.sqrt(np.sum((refined-original)**2,axis=1))
        original_area = abs(cv2.contourArea(original))
        area_ratio = abs(cv2.contourArea(refined))/original_area if original_area else 0.
        audit.update(proposed_corners=refined.tolist(),
                     maximum_displacement_px=round(float(displacement.max()),6),
                     area_ratio=round(float(area_ratio),6))
        if (np.isfinite(refined).all() and float(displacement.max()) <= 2.0 and
                cv2.isContourConvex(refined) and .92 <= area_ratio <= 1.08):
            before = _geometry_classes(frame,original,calibration)
            before_unknown = [key for key,value in before.items() if value == 'unknown']
            audit['before_unknown_cells'] = before_unknown
            if not before_unknown:
                audit['reason'] = 'original_geometry_already_readable'
                return original,audit
            after = _geometry_classes(frame,refined,calibration)
            after_unknown = [key for key,value in after.items() if value == 'unknown']
            known_unchanged = all(value == 'unknown' or after[key] == value for key,value in before.items())
            audit.update(after_unknown_cells=after_unknown,known_observed_classes_unchanged=known_unchanged)
            # Refinement is a fallback for incomplete visual evidence. It can
            # reveal previously unknown cells but must not relabel any already
            # observed class. No expected/actual scene values enter this gate.
            if len(after_unknown) < len(before_unknown) and known_unchanged:
                audit.update(accepted=True, used_corners=refined.tolist(), reason='bounded_subpixel_edges')
                return refined, audit
            # OpenCV's single-code and multi-code detectors can estimate the
            # same QR edges differently. Try the existing single-code reader
            # only for this uniquely identified code, under the same bounds.
            if expected_qr is not None:
                text, single, _ = cv2.QRCodeDetector().detectAndDecode(frame)
                if text == expected_qr and single is not None:
                    single = np.asarray(single,dtype=np.float32).reshape(4,2)
                    single_shift = float(np.linalg.norm(single-original,axis=1).max())
                    single_area = abs(cv2.contourArea(single))/original_area
                    fallback = {'decoded_qr':text,'corners':single.tolist(),
                                'maximum_displacement_px':single_shift,'area_ratio':single_area}
                    audit['single_code_candidate'] = fallback
                    if (np.isfinite(single).all() and single_shift<=2.0
                            and cv2.isContourConvex(single) and .92<=single_area<=1.08):
                        classes = _geometry_classes(frame,single,calibration)
                        unknown = [key for key,value in classes.items() if value=='unknown']
                        stable = all(value=='unknown' or classes[key]==value for key,value in before.items())
                        fallback.update(unknown_cells=unknown,known_observed_classes_unchanged=stable)
                        if len(unknown)<len(before_unknown) and stable:
                            audit.update(accepted=True,used_corners=single.tolist(),
                                reason='bounded_single_code_edges',after_unknown_cells=unknown)
                            return single,audit
            audit['reason'] = 'no_safe_visual_completeness_improvement'
            return original,audit
        audit['reason'] = 'refinement_exceeds_geometry_bounds'
    except cv2.error:
        audit['reason'] = 'subpixel_estimation_failed'
    return original, audit


def inspect_cabinet(frame, cabinet_id, expected_cells, calibration):
    """Return ``(observation, annotated_bgr)`` without consulting scene truth.

    ``cabinet_id`` accepts A/B or CAB:A/CAB:B.  Pixel ROIs in ``calibration``
    refer to a rectified reference board.  QR corner coordinates refer to the
    inner code, excluding the white quiet zone, exactly as OpenCV returns them.

    Top-level statuses are compatible with the existing three-choice policy:
    normal, color_mismatch, unreadable, identity_mismatch, ambiguous.  Individual
    cell status distinguishes correct, empty, missing, unexpected, mismatch and
    unknown.  Count differences remain null if the observation is incomplete.
    """
    if (not isinstance(frame, np.ndarray) or frame.ndim != 3 or frame.shape[2] != 3
            or frame.size == 0 or frame.dtype != np.uint8):
        raise ValueError('frame must be a nonempty uint8 BGR image')
    cabinet_id = str(cabinet_id).removeprefix('CAB:')
    if cabinet_id not in ('A', 'B'):
        raise ValueError('Unknown cabinet ID')
    _validate(expected_cells, calibration)
    expected_qr = 'CAB:'+cabinet_id
    candidates = _decode(frame)
    annotated = frame.copy()
    result = {
        'schema_version': 1, 'cabinet_id': cabinet_id, 'expected_qr': expected_qr,
        'decoded_qr': candidates[0][0] if len(candidates) == 1 else None,
        'decoded_qrs': [candidate[0] for candidate in candidates], 'label_count': len(candidates),
        'status': 'unreadable', 'source': 'robot_rgb_pixels',
        'method': 'opencv_qr_homography_hsv_grid', 'image_quality': 'unreadable',
        'cells': {}, 'complete': False,
    }
    homography = inverse = normalized = None
    if len(candidates) > 1:
        result['status'] = 'ambiguous'
    elif len(candidates) == 1:
        text, points = candidates[0]
        cv2.polylines(annotated, [points.astype(np.int32)], True, (0, 215, 240), 2)
        if text != expected_qr:
            result['status'] = 'identity_mismatch'
        else:
            points, result['qr_corner_refinement'] = _refine_qr_corners(
                frame, points, calibration, calibration.get('refine_qr_corners',True),expected_qr=text)
            x, y, width, height = calibration['qr_rect']
            reference = np.float32([[x, y], [x+width, y], [x+width, y+height], [x, y+height]])
            try:
                homography = cv2.getPerspectiveTransform(points, reference)
                inverse = np.linalg.inv(homography)
                if not np.isfinite(inverse).all():
                    raise ValueError('Invalid QR transform')
                normalized = cv2.warpPerspective(frame, homography, tuple(calibration['image_size']))
            except (ValueError, np.linalg.LinAlgError, cv2.error):
                homography = inverse = normalized = None

    for name in CELL_IDS:
        expected = expected_cells[name]
        observed, ratios, reason = 'unknown', {}, 'cabinet_not_localized'
        polygon = None
        if inverse is not None:
            x0, y0, x1, y1 = calibration['cells'][name]
            rect = np.float32([[[x0, y0], [x1, y0], [x1, y1], [x0, y1]]])
            original = cv2.perspectiveTransform(rect, inverse)[0]
            inside = (np.isfinite(original).all() and
                ((original[:, 0] >= 0) & (original[:, 0] < frame.shape[1]) &
                 (original[:, 1] >= 0) & (original[:, 1] < frame.shape[0])).all())
            if not inside:
                reason = 'outside_camera'
            elif abs(cv2.contourArea(original)) < calibration.get('minimum_cell_area_px', 144):
                reason = 'insufficient_pixel_resolution'
            else:
                polygon = original.astype(np.int32)
                local_calibration = {**calibration, '_cell_rect':[int(x0),int(y0),int(x1),int(y1)]}
                observed, ratios, reason = classify_cell(
                    normalized[int(y0):int(y1), int(x0):int(x1)], local_calibration)
        if observed == 'unknown':
            status = 'unknown'
        elif observed == expected:
            status = 'empty' if observed == 'empty' else 'correct'
        elif observed == 'empty':
            status = 'missing'
        elif expected == 'empty':
            status = 'unexpected'
        else:
            status = 'mismatch'
        cell = {'observed': observed, 'expected': expected, 'status': status,
                'matches': observed != 'unknown' and observed == expected,
                'ratios': ratios, 'reason': reason}
        if polygon is not None:
            cell['image_polygon'] = polygon.tolist()
            border = (36, 172, 29) if cell['matches'] else (25, 50, 225) if observed != 'unknown' else (0, 170, 245)
            cv2.polylines(annotated, [polygon], True, border, 2)
            at = tuple(polygon[0])
            cv2.putText(annotated, name+':'+observed, (int(at[0])+2, int(at[1])+15),
                        cv2.FONT_HERSHEY_SIMPLEX, .36, border, 1, cv2.LINE_AA)
        result['cells'][name] = cell

    counts = Counter(cell['observed'] for cell in result['cells'].values())
    expected_counts = Counter(expected_cells.values())
    result['counts'] = {state: counts[state] for state in STATES}
    result['expected_counts'] = {state: expected_counts[state] for state in STATES}
    result['complete'] = counts['unknown'] == 0
    result['count_differences'] = {state: counts[state]-expected_counts[state] if result['complete'] else None
                                   for state in (*COLORS, 'empty')}
    result['count_bounds'] = {state: {'minimum': counts[state], 'maximum': counts[state]+counts['unknown']}
                              for state in (*COLORS, 'empty')}
    mismatches = [key for key, cell in result['cells'].items()
                  if cell['observed'] != 'unknown' and not cell['matches']]
    result['mismatched_cells'] = mismatches
    result['unknown_cells'] = [key for key, cell in result['cells'].items() if cell['observed'] == 'unknown']
    if homography is not None:
        result['status'] = 'color_mismatch' if mismatches else 'normal' if result['complete'] else 'unreadable'
    if result['complete']:
        result['image_quality'] = 'clear'
    # Aggregate adapter for the already-tested three-option Laya client.  This
    # field is deliberately labeled: it is not a measured color of one object.
    grid_relation = 'all_cells_match_plan' if result['status'] == 'normal' else (
        'known_cells_mismatch_plan' if mismatches else 'unknown')
    result['model_observation'] = {
        'station': 'inspection_'+cabinet_id.lower(), 'qr': result['decoded_qr'], 'expected_qr': expected_qr,
        'observed_color': grid_relation, 'expected_color': 'all_cells_match_plan',
        'color_semantics': 'aggregate_grid_comparison_not_single_color',
        'image_quality': result['image_quality'], 'label_count': result['label_count'],
        'status': result['status'], 'cabinet_id': cabinet_id,
        'complete': result['complete'], 'mismatched_cells': mismatches, 'unknown_cells': result['unknown_cells'],
        'counts': result['counts'], 'expected_counts': result['expected_counts'],
    }
    cv2.rectangle(annotated, (0, 0), (frame.shape[1], 29), (17, 30, 38), -1)
    cv2.putText(annotated, expected_qr+' | '+result['status']+' | readable '+str(8-counts['unknown'])+'/8',
                (8, 20), cv2.FONT_HERSHEY_SIMPLEX, .47, (245, 245, 245), 1, cv2.LINE_AA)
    return result, annotated

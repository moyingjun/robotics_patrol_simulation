#!/usr/bin/env python3
"""Standalone, pure-Python obstacle placement validator (Worker C).

The operator UI asks the server "may a pallet be dropped here?" before it
shows a green footprint, and the confirmation endpoint asks again (a fresh
same-run check) before the spawn is committed.  This module is the single
source of truth for that decision.  It has no ROS, Gazebo, NumPy, network or
DOM dependency: it only inspects the pose, the occupancy grid metadata/cells
and the protected zones supplied by the caller.

Public API
----------
``validate_placement(pose_map, grid, protected) -> {"ok": bool, "reason": str|None}``

Coordinate conventions
----------------------
* ``pose_map`` is ``[x, y]`` in metres in the map frame.  The pallet yaw is
  fixed at 0, so its footprint is an axis-aligned square of
  ``PALLET_SIZE_M`` x ``PALLET_SIZE_M`` metres centred on the pose.
* ``grid`` follows ROS ``OccupancyGrid`` metadata:
  ``width``, ``height`` (cells), ``resolution_m`` (metres per cell),
  ``origin_xy`` (metres, lower-left corner of cell ``(0, 0)``) and ``cells``
  (row-major, bottom row first, int8: ``0`` free, ``> 0`` occupied,
  ``-1`` unknown).
* ``protected`` is ``{"rects": [[xmin, ymin, xmax, ymax], ...],
  "circles": [[x, y, radius], ...]}`` in the same metre coordinates.  Rects
  are rack footprints, circles are HOME / observation stations / the robot.
  Both members are required (pass empty lists when there is nothing to
  protect); missing members are treated as malformed data.

Failure policy
--------------
Fail closed.  Anything absent, malformed, non-finite or outside the int8
range produces ``{"ok": False, "reason": ...}`` rather than an exception.
Every cell touched by the *full* footprint is checked: a free pose centre is
not enough when any overlapped cell is unknown or occupied.

Reasons
-------
``malformed_pose_map``, ``malformed_grid``, ``malformed_protected``,
``outside_map``, ``unknown_cell``, ``occupied_cell``,
``protected_rectangle``, ``protected_circle``, ``malformed_input``
(internal catch-all).
"""

from __future__ import annotations

import math
import numbers
from collections.abc import Mapping, Sequence

__all__ = ["PALLET_SIZE_M", "validate_placement"]

#: Side length of the square pallet footprint, in metres.
PALLET_SIZE_M = 0.30
PALLET_HALF_M = PALLET_SIZE_M / 2.0

# Numerical tolerance for geometric comparisons.  It is deliberately far
# below the cell resolution so only exactly-touching edges are ignored,
# while a genuine (even tiny) overlap is still detected.
_EPS = 1e-9

_INT8_MAX = 127
_UNKNOWN = -1
_FREE = 0

_MISSING = object()


class _Rejected(Exception):
    """Internal control-flow exception carrying a public reason string."""

    def __init__(self, reason: str) -> None:
        super().__init__(reason)
        self.reason = reason


# ---------------------------------------------------------------------------
# Small validation helpers
# ---------------------------------------------------------------------------

def _is_number(value) -> bool:
    if isinstance(value, bool) or not isinstance(value, numbers.Real):
        return False
    try:
        return math.isfinite(float(value))
    except (OverflowError, ValueError, TypeError):
        return False


def _is_sequence(value) -> bool:
    """True for list/tuple-like containers (not strings/bytes)."""
    return isinstance(value, Sequence) and not isinstance(
        value, (str, bytes, bytearray)
    )


def _member(obj, name):
    """Read a mapping key or an object attribute; return _MISSING if absent."""
    if isinstance(obj, Mapping):
        return obj.get(name, _MISSING)
    return getattr(obj, name, _MISSING)


def _positive_int(value, reason: str) -> int:
    if isinstance(value, bool):
        raise _Rejected(reason)
    if isinstance(value, numbers.Integral):
        number = int(value)
        if number <= 0:
            raise _Rejected(reason)
        return number
    if isinstance(value, float):
        if not math.isfinite(value) or not value.is_integer() or value <= 0:
            raise _Rejected(reason)
        return int(value)
    raise _Rejected(reason)


def _positive_real(value, reason: str) -> float:
    if isinstance(value, bool) or not isinstance(value, numbers.Real):
        raise _Rejected(reason)
    try:
        number = float(value)
    except (OverflowError, ValueError, TypeError):
        raise _Rejected(reason) from None
    if not math.isfinite(number) or number <= 0.0:
        raise _Rejected(reason)
    return number


def _pose(pose_map) -> tuple[float, float]:
    if not _is_sequence(pose_map) or len(pose_map) != 2:
        raise _Rejected("malformed_pose_map")
    x, y = pose_map
    if not _is_number(x) or not _is_number(y):
        raise _Rejected("malformed_pose_map")
    return float(x), float(y)


def _grid(grid):
    """Validate grid metadata; return a normalised tuple.

    Returns ``(width, height, resolution, origin_x, origin_y, cells,
    wrap_bytes)``.  Cell values are validated lazily because only the cells
    under the footprint matter for one query (maps can be millions of cells).
    """
    if grid is None:
        raise _Rejected("malformed_grid")

    width = _positive_int(_member(grid, "width"), "malformed_grid")
    height = _positive_int(_member(grid, "height"), "malformed_grid")
    resolution = _positive_real(_member(grid, "resolution_m"), "malformed_grid")

    origin = _member(grid, "origin_xy")
    if not _is_sequence(origin) or len(origin) != 2:
        raise _Rejected("malformed_grid")
    origin_x, origin_y = origin
    if not _is_number(origin_x) or not _is_number(origin_y):
        raise _Rejected("malformed_grid")

    cells = _member(grid, "cells")
    if cells is _MISSING or isinstance(cells, str) or isinstance(cells, Mapping):
        raise _Rejected("malformed_grid")
    try:
        cell_count = len(cells)
    except TypeError:
        raise _Rejected("malformed_grid") from None
    if cell_count != width * height:
        raise _Rejected("malformed_grid")

    # ``bytes``/``bytearray``/``memoryview`` expose int8 cells as 0..255;
    # values above 127 are interpreted as two's-complement negatives.
    wrap_bytes = isinstance(cells, (bytes, bytearray, memoryview))
    return (
        width,
        height,
        resolution,
        float(origin_x),
        float(origin_y),
        cells,
        wrap_bytes,
    )


def _cell_value(cells, index: int, wrap_bytes: bool) -> int:
    try:
        raw = cells[index]
    except (IndexError, KeyError, TypeError):
        raise _Rejected("malformed_grid") from None
    if isinstance(raw, bool) or not isinstance(raw, numbers.Integral):
        raise _Rejected("malformed_grid")
    raw = int(raw)
    if wrap_bytes and raw > _INT8_MAX:
        raw -= 256
    if raw < _UNKNOWN or raw > _INT8_MAX:
        raise _Rejected("malformed_grid")
    return raw


def _protected(protected):
    """Validate protected zones; return ``(rects, circles)`` tuples."""
    if protected is None:
        raise _Rejected("malformed_protected")

    raw_rects = _member(protected, "rects")
    raw_circles = _member(protected, "circles")
    if raw_rects is _MISSING or raw_circles is _MISSING:
        raise _Rejected("malformed_protected")
    if not _is_sequence(raw_rects) or not _is_sequence(raw_circles):
        raise _Rejected("malformed_protected")

    rects = []
    for item in raw_rects:
        if not _is_sequence(item) or len(item) != 4:
            raise _Rejected("malformed_protected")
        if not all(_is_number(value) for value in item):
            raise _Rejected("malformed_protected")
        xmin, ymin, xmax, ymax = (float(value) for value in item)
        if xmax < xmin or ymax < ymin:
            raise _Rejected("malformed_protected")
        rects.append((xmin, ymin, xmax, ymax))

    circles = []
    for item in raw_circles:
        if not _is_sequence(item) or len(item) != 3:
            raise _Rejected("malformed_protected")
        if not all(_is_number(value) for value in item):
            raise _Rejected("malformed_protected")
        cx, cy, radius = (float(value) for value in item)
        if radius < 0.0:
            raise _Rejected("malformed_protected")
        circles.append((cx, cy, radius))

    return rects, circles


def _axis_indices(start: float, end: float, origin: float, resolution: float):
    """Yield cell indices (0-based, unclamped) whose span overlaps the range.

    Touching an edge with zero overlap is *not* an overlap; any positive
    overlap greater than the numerical tolerance is.
    """
    first = int(math.floor((start - origin) / resolution))
    last = int(math.ceil((end - origin) / resolution))
    for index in range(first, last + 1):
        cell_start = origin + index * resolution
        cell_end = cell_start + resolution
        if (cell_end - start) > _EPS and (end - cell_start) > _EPS:
            yield index


# ---------------------------------------------------------------------------
# Public entry point
# ---------------------------------------------------------------------------

def validate_placement(pose_map, grid, protected):
    """Validate a pallet placement; never raises, always fails closed."""
    try:
        return _validate(pose_map, grid, protected)
    except _Rejected as exc:
        return {"ok": False, "reason": exc.reason}
    except Exception:  # defensive: any unforeseen input shape fails closed
        return {"ok": False, "reason": "malformed_input"}


def _validate(pose_map, grid, protected):
    x, y = _pose(pose_map)
    width, height, resolution, origin_x, origin_y, cells, wrap_bytes = _grid(grid)
    rects, circles = _protected(protected)

    # Full axis-aligned pallet footprint (yaw fixed at 0).
    fx0 = x - PALLET_HALF_M
    fx1 = x + PALLET_HALF_M
    fy0 = y - PALLET_HALF_M
    fy1 = y + PALLET_HALF_M

    map_x1 = origin_x + width * resolution
    map_y1 = origin_y + height * resolution
    if (
        fx0 < origin_x - _EPS
        or fy0 < origin_y - _EPS
        or fx1 > map_x1 + _EPS
        or fy1 > map_y1 + _EPS
    ):
        raise _Rejected("outside_map")

    # Every cell overlapped by the footprint must exist and be free.
    for row in _axis_indices(fy0, fy1, origin_y, resolution):
        if row < 0 or row >= height:
            raise _Rejected("outside_map")
        row_offset = row * width
        for col in _axis_indices(fx0, fx1, origin_x, resolution):
            if col < 0 or col >= width:
                raise _Rejected("outside_map")
            value = _cell_value(cells, row_offset + col, wrap_bytes)
            if value == _UNKNOWN:
                raise _Rejected("unknown_cell")
            if value != _FREE:
                raise _Rejected("occupied_cell")

    # Protected rectangles (rack footprints): closed intersection, so merely
    # touching a protected boundary is rejected as well.
    for rxmin, rymin, rxmax, rymax in rects:
        if (
            fx0 <= rxmax + _EPS
            and fx1 >= rxmin - _EPS
            and fy0 <= rymax + _EPS
            and fy1 >= rymin - _EPS
        ):
            raise _Rejected("protected_rectangle")

    # Protected circles (HOME / observation stations / the robot): reject
    # when the circle touches or enters the footprint square.
    for cx, cy, radius in circles:
        nearest_x = min(max(cx, fx0), fx1)
        nearest_y = min(max(cy, fy0), fy1)
        if math.hypot(cx - nearest_x, cy - nearest_y) <= radius + _EPS:
            raise _Rejected("protected_circle")

    return {"ok": True, "reason": None}

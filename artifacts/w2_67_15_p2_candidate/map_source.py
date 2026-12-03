"""P2-A: OccupancyGrid snapshot parsing and map-boundary checks.

Offline only.  A *map snapshot document* is the JSON shape of a
``nav_msgs/OccupancyGrid``::

    {"frame_id": "map", "width": 162, "height": 122, "resolution": 0.05,
     "origin": {"x": -1.436, "y": -3.05, "yaw": 0.0},
     "occupancy": [-1 | 0..100, ...],          # length = width * height
     "cost": [0..255, ...],                    # optional Nav2 costmap snapshot
     "cost_epoch": "…" }                       # optional caller snapshot tag

Semantic rules, applied in order:

* ``frame_id`` must be a non-empty string; the request frame must equal it
  (``FRAME_MISMATCH``), so a polygon drawn in another frame can never be
  silently reinterpreted.
* ``origin.yaw``: the w266 contract transforms are yaw-aware and the geometry
  layer rounds ring vertices to 1 µm in the *grid* frame after transforming,
  so rotation IS supported — with two documented approximations (1 µm vertex
  rounding; the per-cell rack-box test over-approximates a rotated cell by its
  map-frame AABB).  A non-finite yaw or |yaw| > pi is rejected outright.
* occupancy values must be ``-1`` or ``0..100`` (w266 trinary contract); cost
  values, when present, must be integers ``0..255``.
* ``map_document_from_yaml`` converts a nav2_map_server YAML + PGM pair into
  the same document shape (pure Python, via the w266 contract).
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Mapping, Sequence

from _upstream import region_geometry as rg
from reused import map_contract as mc
from diagnostics import PlanError

MAX_YAW_RAD = math.pi
_NEG1_SENTINEL = -1


@dataclass(frozen=True)
class MapSnapshot:
    """A validated map snapshot, ready to back a ``region_geometry.GridView``."""

    info: mc.MapInfo
    occupancy: tuple
    cost: tuple | None
    cost_epoch: str | None
    frame_id: str

    def view(self) -> rg.GridView:
        return rg.GridView(self.info, self.occupancy, self.cost, self.cost_epoch)


def _finite(value, name: str, field: str) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise PlanError("INVALID_NUMBER", f"{name} must be a finite number, got {value!r}", field)
    result = float(value)
    if not math.isfinite(result):
        raise PlanError("INVALID_NUMBER", f"{name} must be finite", field)
    return result


def _positive_int(value, name: str, field: str) -> int:
    if isinstance(value, bool) or not isinstance(value, int) or value <= 0:
        raise PlanError("INVALID_NUMBER", f"{name} must be a positive integer, got {value!r}", field)
    return value


def parse_map_document(document: Mapping, *, field: str = "/map") -> MapSnapshot:
    """Validate one map snapshot document and freeze it into a MapSnapshot."""
    if not isinstance(document, Mapping):
        raise PlanError("MAP_SHAPE", "map must be a JSON object", field)

    frame_id = document.get("frame_id")
    if not isinstance(frame_id, str) or not frame_id:
        raise PlanError("FRAME_REQUIRED", "map.frame_id must be a non-empty string",
                        f"{field}/frame_id")

    width = _positive_int(document.get("width"), "width", f"{field}/width")
    height = _positive_int(document.get("height"), "height", f"{field}/height")
    resolution = _finite(document.get("resolution"), "resolution", f"{field}/resolution")
    if resolution <= 0:
        raise PlanError("INVALID_RESOLUTION", "resolution must be > 0", f"{field}/resolution")

    origin = document.get("origin")
    if not isinstance(origin, Mapping):
        raise PlanError("ORIGIN_SHAPE", "map.origin must be an object with x, y, yaw",
                        f"{field}/origin")
    origin_x = _finite(origin.get("x"), "origin.x", f"{field}/origin/x")
    origin_y = _finite(origin.get("y"), "origin.y", f"{field}/origin/y")
    origin_yaw = _finite(origin.get("yaw"), "origin.yaw", f"{field}/origin/yaw")
    if abs(origin_yaw) > MAX_YAW_RAD:
        raise PlanError("ORIGIN_YAW_RANGE", f"origin.yaw must be within [-pi, pi], got {origin_yaw}",
                        f"{field}/origin/yaw")

    occupancy = document.get("occupancy")
    if not isinstance(occupancy, (list, tuple)):
        raise PlanError("OCCUPANCY_SHAPE", "map.occupancy must be an array", f"{field}/occupancy")
    try:
        cleaned = mc.validate_occupancy_data(
            mc.MapInfo(width=width, height=height, resolution=resolution,
                       origin_x=origin_x, origin_y=origin_y, origin_yaw=origin_yaw,
                       frame_id=frame_id),
            occupancy)
    except (mc.MapContractError, ValueError) as error:
        raise PlanError("OCCUPANCY_INVALID", str(error), f"{field}/occupancy") from None

    cost_raw = document.get("cost")
    cost = None
    if cost_raw is not None:
        if not isinstance(cost_raw, (list, tuple)) or len(cost_raw) != width * height:
            raise PlanError("GRID_SHAPE",
                            f"cost length must equal width*height = {width * height}",
                            f"{field}/cost")
        cleaned_cost = []
        for index, value in enumerate(cost_raw):
            if isinstance(value, bool) or not isinstance(value, int) or not 0 <= value <= 255:
                raise PlanError("COST_INVALID",
                                f"cost[{index}] must be an integer in 0..255, got {value!r}",
                                f"{field}/cost")
            cleaned_cost.append(value)
        cost = tuple(cleaned_cost)

    cost_epoch = document.get("cost_epoch")
    if cost_epoch is not None and (not isinstance(cost_epoch, str) or not cost_epoch):
        raise PlanError("COST_EPOCH_SHAPE", "cost_epoch must be a non-empty string when present",
                        f"{field}/cost_epoch")

    info = mc.MapInfo(width=width, height=height, resolution=resolution,
                      origin_x=origin_x, origin_y=origin_y, origin_yaw=origin_yaw,
                      frame_id=frame_id)
    return MapSnapshot(info=info, occupancy=cleaned, cost=cost,
                       cost_epoch=cost_epoch, frame_id=frame_id)


def check_frame(requested_frame: str, snapshot: MapSnapshot, *, field: str = "/frame") -> None:
    """The request frame and the snapshot frame must name the same frame."""
    if requested_frame != snapshot.frame_id:
        raise PlanError("FRAME_MISMATCH",
                        f"request frame {requested_frame!r} != map snapshot frame "
                        f"{snapshot.frame_id!r}", field)


def check_polygons_inside_map(rings, snapshot: MapSnapshot, *,
                              field: str = "/spec/scope/polygons") -> None:
    """Every quantised ring vertex must address a cell inside the map.

    The half-open rule is exactly the w266 contract's ``map_to_cell``: a vertex
    on the low origin edge is inside; a vertex on the far outer edge or beyond
    it is not a cell and is rejected as ``POLYGON_OUTSIDE_MAP`` — the region is
    never silently clipped at the map boundary.
    """
    info = snapshot.info
    for ring_index, ring in enumerate(rings):
        for vertex_index, (x_mm, y_mm) in enumerate(ring):
            try:
                mc.map_to_cell(x_mm / rg.MM, y_mm / rg.MM, info)
            except mc.MapOutOfBounds:
                raise PlanError(
                    "POLYGON_OUTSIDE_MAP",
                    f"vertex ({x_mm}, {y_mm}) mm of ring {ring_index} lies outside the "
                    f"half-open map bounds", f"{field}/{ring_index}/{vertex_index}") from None


def map_document_from_yaml(yaml_path) -> dict:
    """nav2 map_server YAML + PGM -> map snapshot document (offline helper).

    Uses the w266 contract's pure-Python parser; ``frame_id`` is pinned to
    ``map`` exactly as ``load_static_map`` does.  Raises ``PlanError`` with the
    upstream reason preserved on any parse failure.
    """
    try:
        static_map = mc.load_static_map(yaml_path)
    except (mc.MapContractError, OSError, ValueError) as error:
        raise PlanError("MAP_FILE_INVALID", str(error), "/map") from None
    return {
        "frame_id": static_map.info.frame_id,
        "width": static_map.info.width,
        "height": static_map.info.height,
        "resolution": static_map.info.resolution,
        "origin": {"x": static_map.info.origin_x, "y": static_map.info.origin_y,
                   "yaw": static_map.info.origin_yaw},
        "occupancy": list(static_map.data),
    }

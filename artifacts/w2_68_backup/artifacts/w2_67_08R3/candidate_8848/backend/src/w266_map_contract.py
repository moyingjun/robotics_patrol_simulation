"""W2.66 map contract: one coordinate/classification/render contract.

Pure Python standard library.  No ROS imports, no third-party packages.

Conventions frozen in W2.66_ARCHITECTURE_FREEZE.md:

* ROS ``OccupancyGrid`` data index is ``j * width + i`` with ``j = 0`` at
  the bottom row.  Values: ``-1`` UNKNOWN, ``0..99`` FREE, ``100`` OCCUPIED.
* Image/PNG display row ``v = 0`` is the top row.  The Y flip is::

      v = height - 1 - j
      j = height - 1 - v

* A continuous grid coordinate ``(gx, gy)`` becomes a display coordinate::

      u = gx / resolution
      v = height - gy / resolution

* A display coordinate becomes a continuous grid coordinate::

      gx = u * resolution
      gy = (height - v) * resolution

* Map <-> grid uses the full origin yaw::

      x = ox + cos(yaw) * gx - sin(yaw) * gy
      y = oy + sin(yaw) * gx + cos(yaw) * gy

      gx =  cos(yaw) * (x - ox) + sin(yaw) * (y - oy)
      gy = -sin(yaw) * (x - ox) + cos(yaw) * (y - oy)

No function in this module invents a default width/height/resolution/origin.
All geometry comes from :class:`MapInfo`, which is built from the actual map
metadata.  This is the single source used by the navigation map, the HTTP/PNG
gateway and the browser map viewer.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import math
import re
import struct
import sys
import zlib
from collections import Counter
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Iterable, Sequence

UNKNOWN = -1
FREE = 0
OCCUPIED = 100

CLASS_NAMES = {UNKNOWN: "UNKNOWN", FREE: "FREE", OCCUPIED: "OCCUPIED"}
CLASS_RGB = {
    FREE: (248, 248, 248),
    UNKNOWN: (150, 160, 175),
    OCCUPIED: (20, 20, 20),
}
RGB_CLASS = {rgb: cls for cls, rgb in CLASS_RGB.items()}

BOUND_EPS = 1e-9
CELL_EPS = 1e-9
PNG_SIGNATURE = b"\x89PNG\r\n\x1a\n"
_PGM_WS = b" \t\r\n\v\f"


class MapContractError(ValueError):
    """Base error for the W2.66 map contract."""


class MapOutOfBounds(MapContractError):
    """A map/display coordinate does not identify a valid grid cell."""


class PGMError(MapContractError):
    """Malformed or unsupported PGM file."""


class PNGError(MapContractError):
    """Malformed or unsupported PNG file."""


def _is_int(value: Any) -> bool:
    return isinstance(value, int) and not isinstance(value, bool)


def _finite(value: Any, name: str) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise MapContractError(f"{name} must be a finite number, got {value!r}")
    result = float(value)
    if not math.isfinite(result):
        raise MapContractError(f"{name} must be finite, got {value!r}")
    return result


@dataclass(frozen=True)
class MapInfo:
    """Actual metadata of one OccupancyGrid.

    ``origin_yaw`` is the third element of ``nav_msgs/OccupancyGrid.info.origin``
    and is part of every transform.  It is not optional in this contract.
    """

    width: int
    height: int
    resolution: float
    origin_x: float
    origin_y: float
    origin_yaw: float = 0.0
    frame_id: str = "map"
    stamp_ns: int = 0

    def __post_init__(self) -> None:
        if not _is_int(self.width) or self.width <= 0:
            raise MapContractError(f"width must be a positive int, got {self.width!r}")
        if not _is_int(self.height) or self.height <= 0:
            raise MapContractError(f"height must be a positive int, got {self.height!r}")
        if _finite(self.resolution, "resolution") <= 0.0:
            raise MapContractError(f"resolution must be > 0, got {self.resolution!r}")
        _finite(self.origin_x, "origin_x")
        _finite(self.origin_y, "origin_y")
        _finite(self.origin_yaw, "origin_yaw")
        if not isinstance(self.frame_id, str) or not self.frame_id:
            raise MapContractError("frame_id must be a non-empty string")
        if not _is_int(self.stamp_ns) or self.stamp_ns < 0:
            raise MapContractError("stamp_ns must be a non-negative int")

    @property
    def origin(self) -> tuple[float, float, float]:
        return (float(self.origin_x), float(self.origin_y), float(self.origin_yaw))

    @property
    def cell_count(self) -> int:
        return self.width * self.height

    @property
    def extent(self) -> tuple[float, float]:
        return (self.width * self.resolution, self.height * self.resolution)


def _check_cell(i: int, j: int, info: MapInfo) -> None:
    if not _is_int(i) or not _is_int(j):
        raise MapOutOfBounds(f"cell indices must be ints, got ({i!r}, {j!r})")
    if not (0 <= i < info.width and 0 <= j < info.height):
        raise MapOutOfBounds(
            f"cell ({i}, {j}) outside {info.width}x{info.height}"
        )


def _check_display_cell(u: int, v: int, info: MapInfo) -> None:
    if not _is_int(u) or not _is_int(v):
        raise MapOutOfBounds(f"display indices must be ints, got ({u!r}, {v!r})")
    if not (0 <= u < info.width and 0 <= v < info.height):
        raise MapOutOfBounds(
            f"display cell ({u}, {v}) outside {info.width}x{info.height}"
        )


def grid_xy_to_map(gx: float, gy: float, info: MapInfo) -> tuple[float, float]:
    """Continuous grid coordinate -> map frame coordinate (yaw aware)."""
    gx = _finite(gx, "gx")
    gy = _finite(gy, "gy")
    c = math.cos(info.origin_yaw)
    s = math.sin(info.origin_yaw)
    return (
        info.origin_x + c * gx - s * gy,
        info.origin_y + s * gx + c * gy,
    )


def map_to_grid_xy(x: float, y: float, info: MapInfo) -> tuple[float, float]:
    """Map frame coordinate -> continuous grid coordinate (yaw aware)."""
    x = _finite(x, "x")
    y = _finite(y, "y")
    c = math.cos(info.origin_yaw)
    s = math.sin(info.origin_yaw)
    dx = x - info.origin_x
    dy = y - info.origin_y
    return (c * dx + s * dy, -s * dx + c * dy)


def cell_corner_to_map(i: int, j: int, info: MapInfo) -> tuple[float, float]:
    """Lower-left corner of grid cell ``(i, j)`` in the map frame."""
    _check_cell(i, j, info)
    return grid_xy_to_map(i * info.resolution, j * info.resolution, info)


def cell_center_to_map(i: int, j: int, info: MapInfo) -> tuple[float, float]:
    """Center of grid cell ``(i, j)``.  The +0.5 is used only here."""
    _check_cell(i, j, info)
    return grid_xy_to_map(
        (i + 0.5) * info.resolution,
        (j + 0.5) * info.resolution,
        info,
    )


def _continuous_grid_to_cell(gx: float, gy: float, info: MapInfo) -> tuple[int, int]:
    """Floor a continuous grid coordinate to a cell.

    Points on an internal cell boundary belong to the right/upper cell (floor).
    The outer upper/right edge (``gx == width * resolution``) is *not* a cell.
    A tiny floating-point tolerance is applied only to avoid rejecting a point
    that is mathematically on a boundary but lands at ``W - 1e-16`` cells.
    """
    gx = _finite(gx, "gx")
    gy = _finite(gy, "gy")
    max_gx = info.width * info.resolution
    max_gy = info.height * info.resolution
    if gx < -BOUND_EPS or gx > max_gx + BOUND_EPS:
        raise MapOutOfBounds(f"gx={gx} outside [0, {max_gx}]")
    if gy < -BOUND_EPS or gy > max_gy + BOUND_EPS:
        raise MapOutOfBounds(f"gy={gy} outside [0, {max_gy}]")

    i = int(math.floor(gx / info.resolution + CELL_EPS))
    j = int(math.floor(gy / info.resolution + CELL_EPS))

    # Clamp only the tiny negative epsilon region; never clamp the outer edge.
    if i < 0 and gx >= -BOUND_EPS:
        i = 0
    if j < 0 and gy >= -BOUND_EPS:
        j = 0
    if not (0 <= i < info.width) or not (0 <= j < info.height):
        raise MapOutOfBounds(
            f"point ({gx}, {gy}) is on/beyond the outer edge of "
            f"{info.width}x{info.height} @ {info.resolution}"
        )
    return (i, j)


def map_to_cell(x: float, y: float, info: MapInfo) -> tuple[int, int]:
    """Map point -> grid cell ``(i, j)`` using floor indexing."""
    gx, gy = map_to_grid_xy(x, y, info)
    return _continuous_grid_to_cell(gx, gy, info)


def map_cell_to_display_cell(i: int, j: int, info: MapInfo) -> tuple[int, int]:
    """Grid cell -> display cell ``(u, v)``; row v=0 is the top image row."""
    _check_cell(i, j, info)
    return (i, info.height - 1 - j)


def display_cell_to_map_cell(u: int, v: int, info: MapInfo) -> tuple[int, int]:
    """Display cell ``(u, v)`` -> grid cell ``(i, j)``; this is the Y flip."""
    _check_display_cell(u, v, info)
    return (u, info.height - 1 - v)


def map_row_to_display_row(j: int, info: MapInfo) -> int:
    if not _is_int(j) or not (0 <= j < info.height):
        raise MapOutOfBounds(f"grid row {j!r} outside [0, {info.height})")
    return info.height - 1 - j


def display_row_to_map_row(v: int, info: MapInfo) -> int:
    if not _is_int(v) or not (0 <= v < info.height):
        raise MapOutOfBounds(f"display row {v!r} outside [0, {info.height})")
    return info.height - 1 - v


def map_to_display(x: float, y: float, info: MapInfo) -> tuple[float, float]:
    """Map point -> continuous display pixel coordinate ``(u, v)``.

    ``u`` grows right, ``v`` grows down.  Cell centers map to half-pixel
    coordinates, e.g. cell (0, 0) center -> ``(0.5, H - 0.5)``.
    """
    gx, gy = map_to_grid_xy(x, y, info)
    return (gx / info.resolution, info.height - gy / info.resolution)


def display_to_map(u: float, v: float, info: MapInfo) -> tuple[float, float]:
    """Continuous display pixel coordinate -> map point.

    The closed outer rectangle ``[0, W] x [0, H]`` is accepted because it is a
    boundary of the image; use :func:`display_to_cell` for strict pixel cells.
    """
    u = _finite(u, "u")
    v = _finite(v, "v")
    if not (-BOUND_EPS <= u <= info.width + BOUND_EPS):
        raise MapOutOfBounds(f"u={u} outside [0, {info.width}]")
    if not (-BOUND_EPS <= v <= info.height + BOUND_EPS):
        raise MapOutOfBounds(f"v={v} outside [0, {info.height}]")
    u = min(max(u, 0.0), float(info.width))
    v = min(max(v, 0.0), float(info.height))
    gx = u * info.resolution
    gy = (info.height - v) * info.resolution
    return grid_xy_to_map(gx, gy, info)


def map_cell_center_to_display(i: int, j: int, info: MapInfo) -> tuple[float, float]:
    """Center of grid cell ``(i, j)`` in display coordinates."""
    x, y = cell_center_to_map(i, j, info)
    return map_to_display(x, y, info)


def display_cell_center(u: int, v: int) -> tuple[float, float]:
    """Continuous display coordinate of display cell ``(u, v)`` center."""
    return (u + 0.5, v + 0.5)


def display_cell_center_to_map(u: int, v: int, info: MapInfo) -> tuple[float, float]:
    """Display cell center -> map point, with the Y flip applied once."""
    _check_display_cell(u, v, info)
    cu, cv = display_cell_center(u, v)
    return display_to_map(cu, cv, info)


def display_to_cell(u: float, v: float, info: MapInfo) -> tuple[int, int]:
    """Continuous display pixel -> display cell ``(u_cell, v_cell)``.

    Strict half-open interval: ``0 <= u < W`` and ``0 <= v < H``.  ``u == W``
    and ``v == H`` are the outer edge and do not identify a pixel cell.
    """
    u = _finite(u, "u")
    v = _finite(v, "v")
    if not (0.0 <= u < info.width and 0.0 <= v < info.height):
        raise MapOutOfBounds(f"display point ({u}, {v}) outside [{info.width})x[{info.height})")
    return (int(math.floor(u)), int(math.floor(v)))


# ---------------------------------------------------------------------------
# Occupancy classification
# ---------------------------------------------------------------------------


def classify_occupancy(
    value: int,
    *,
    lethal_threshold: int = OCCUPIED,
    trinary: bool = True,
) -> int:
    """Classify one OccupancyGrid value using Nav2 StaticLayer semantics.

    ``-1`` is UNKNOWN; with ``track_unknown_space: true`` and the default
    ``lethal_threshold: 100``, values ``0..99`` are FREE and values ``>= 100``
    are OCCUPIED.  The W2.66 contract is trinary; the non-trinary branch is
    present only so callers cannot silently pass an unknown value.
    """
    if not _is_int(value):
        raise MapContractError(f"occupancy value must be int, got {value!r}")
    if value < 0:
        return UNKNOWN
    if not trinary:
        return OCCUPIED if value >= lethal_threshold else FREE
    if value >= lethal_threshold:
        return OCCUPIED
    return FREE


def class_name(value: int) -> str:
    return CLASS_NAMES[classify_occupancy(value)]


def classify_pgm_value(
    value: int,
    *,
    maxval: int = 255,
    negate: int = 0,
    occupied_thresh: float = 0.65,
    free_thresh: float = 0.196,
) -> int:
    """Map one PGM sample to OccupancyGrid trinary, matching nav2_map_server.

    ``occ = (maxval - value) / maxval`` for ``negate=0``.  The comparison is
    strict: ``occ > occupied_thresh`` -> OCCUPIED, ``occ < free_thresh`` ->
    FREE, otherwise UNKNOWN.  For the W2.57 PGM this turns 0/205/254 into
    OCCUPIED/UNKNOWN/FREE respectively.
    """
    if not _is_int(value):
        raise MapContractError(f"PGM sample must be int, got {value!r}")
    if not _is_int(maxval) or maxval <= 0 or maxval > 65535:
        raise MapContractError(f"invalid PGM maxval {maxval!r}")
    if not (0 <= value <= maxval):
        raise MapContractError(f"PGM sample {value} outside [0, {maxval}]")
    if negate not in (0, 1):
        raise MapContractError(f"negate must be 0 or 1, got {negate!r}")
    occupied_thresh = _finite(occupied_thresh, "occupied_thresh")
    free_thresh = _finite(free_thresh, "free_thresh")
    if not (0.0 <= free_thresh < occupied_thresh <= 1.0):
        raise MapContractError(
            "thresholds must satisfy 0 <= free_thresh < occupied_thresh <= 1"
        )
    occ = (maxval - value) / float(maxval)
    if negate:
        occ = 1.0 - occ
    if occ > occupied_thresh:
        return OCCUPIED
    if occ < free_thresh:
        return FREE
    return UNKNOWN


def classify_png_rgb(r: int, g: int, b: int) -> int:
    """Classify one rendered RGB pixel by the frozen exact palette."""
    rgb = (int(r), int(g), int(b))
    try:
        return RGB_CLASS[rgb]
    except KeyError as exc:
        raise MapContractError(f"unknown map color {rgb}") from exc


def validate_occupancy_data(info: MapInfo, data: Sequence[int]) -> tuple[int, ...]:
    if len(data) != info.cell_count:
        raise MapContractError(
            f"data length {len(data)} != {info.width}x{info.height}={info.cell_count}"
        )
    cleaned: list[int] = []
    for idx, value in enumerate(data):
        if not _is_int(value):
            raise MapContractError(f"data[{idx}] must be int, got {value!r}")
        if value != UNKNOWN and not (0 <= value <= 100):
            raise MapContractError(
                f"data[{idx}]={value} is not -1 or 0..100"
            )
        cleaned.append(value)
    return tuple(cleaned)


# ---------------------------------------------------------------------------
# PGM
# ---------------------------------------------------------------------------


@dataclass(frozen=True)
class PGMImage:
    width: int
    height: int
    maxval: int
    pixels: tuple[int, ...]
    magic: str = "P5"

    def __post_init__(self) -> None:
        if not _is_int(self.width) or self.width <= 0:
            raise PGMError("PGM width must be positive")
        if not _is_int(self.height) or self.height <= 0:
            raise PGMError("PGM height must be positive")
        if len(self.pixels) != self.width * self.height:
            raise PGMError(
                f"PGM has {len(self.pixels)} samples, expected {self.width * self.height}"
            )


class _TokenReader:
    def __init__(self, data: bytes) -> None:
        self.data = data
        self.pos = 0

    def _skip(self) -> None:
        n = len(self.data)
        while self.pos < n:
            ch = self.data[self.pos : self.pos + 1]
            if ch in _PGM_WS:
                self.pos += 1
            elif ch == b"#":
                while self.pos < n and self.data[self.pos : self.pos + 1] not in b"\r\n":
                    self.pos += 1
            else:
                break

    def token(self) -> bytes:
        self._skip()
        start = self.pos
        while self.pos < len(self.data) and self.data[self.pos : self.pos + 1] not in _PGM_WS:
            self.pos += 1
        if start == self.pos:
            raise PGMError("unexpected end of PGM header")
        return self.data[start : self.pos]

    def consume_single_separator(self) -> None:
        if self.data[self.pos : self.pos + 2] == b"\r\n":
            self.pos += 2
        elif self.pos < len(self.data) and self.data[self.pos : self.pos + 1] in _PGM_WS:
            self.pos += 1
        else:
            raise PGMError("PGM header is not followed by a whitespace separator")


def parse_pgm_bytes(data: bytes) -> PGMImage:
    reader = _TokenReader(data)
    magic_b = reader.token()
    try:
        magic = magic_b.decode("ascii")
    except UnicodeDecodeError as exc:
        raise PGMError("PGM magic is not ASCII") from exc
    if magic not in ("P2", "P5"):
        raise PGMError(f"unsupported PGM magic {magic!r}; only P2/P5")
    width_b = reader.token()
    height_b = reader.token()
    maxval_b = reader.token()
    try:
        width = int(width_b)
        height = int(height_b)
        maxval = int(maxval_b)
    except ValueError as exc:
        raise PGMError(f"invalid PGM dimensions: {width_b!r} {height_b!r} {maxval_b!r}") from exc
    if width <= 0 or height <= 0:
        raise PGMError(f"invalid PGM size {width}x{height}")
    if not (1 <= maxval <= 65535):
        raise PGMError(f"invalid PGM maxval {maxval}")
    reader.consume_single_separator()
    count = width * height
    if magic == "P2":
        pixels = []
        for _ in range(count):
            tok = reader.token()
            try:
                pixels.append(int(tok))
            except ValueError as exc:
                raise PGMError(f"invalid P2 sample {tok!r}") from exc
    else:
        payload = data[reader.pos :]
        if maxval <= 255:
            if len(payload) < count:
                raise PGMError(f"P5 payload {len(payload)} bytes < {count} samples")
            pixels = list(payload[:count])
        else:
            if len(payload) < count * 2:
                raise PGMError(f"P5 16-bit payload {len(payload)} bytes < {count * 2}")
            pixels = [
                struct.unpack(">H", payload[2 * idx : 2 * idx + 2])[0]
                for idx in range(count)
            ]
    for idx, value in enumerate(pixels):
        if not (0 <= value <= maxval):
            raise PGMError(f"P{magic[-1]} sample[{idx}]={value} > maxval {maxval}")
    return PGMImage(width=width, height=height, maxval=maxval, pixels=tuple(pixels), magic=magic)


def load_pgm(path: str | Path) -> PGMImage:
    return parse_pgm_bytes(Path(path).read_bytes())


def pgm_to_occupancy(
    pgm: PGMImage,
    *,
    negate: int = 0,
    occupied_thresh: float = 0.65,
    free_thresh: float = 0.196,
) -> tuple[int, ...]:
    """Convert a PGM to OccupancyGrid data with the image Y flip.

    PGM row ``v`` (top row first) becomes grid row ``j = H - 1 - v``;
    grid data index is ``j * width + i``.
    """
    data = [UNKNOWN] * (pgm.width * pgm.height)
    for v in range(pgm.height):
        j = pgm.height - 1 - v
        base_src = v * pgm.width
        base_dst = j * pgm.width
        for i in range(pgm.width):
            data[base_dst + i] = classify_pgm_value(
                pgm.pixels[base_src + i],
                maxval=pgm.maxval,
                negate=negate,
                occupied_thresh=occupied_thresh,
                free_thresh=free_thresh,
            )
    return tuple(data)


# ---------------------------------------------------------------------------
# PNG
# ---------------------------------------------------------------------------


@dataclass(frozen=True)
class PNGImage:
    width: int
    height: int
    rgb: bytes
    color_type: int

    def __post_init__(self) -> None:
        if len(self.rgb) != self.width * self.height * 3:
            raise PNGError(
                f"PNG RGB length {len(self.rgb)} != {self.width}x{self.height}x3"
            )


def _paeth(a: int, b: int, c: int) -> int:
    p = a + b - c
    pa = abs(p - a)
    pb = abs(p - b)
    pc = abs(p - c)
    if pa <= pb and pa <= pc:
        return a
    if pb <= pc:
        return b
    return c


def decode_png_bytes(data: bytes) -> PNGImage:
    if not data.startswith(PNG_SIGNATURE):
        raise PNGError("missing PNG signature")
    pos = len(PNG_SIGNATURE)
    width = height = bit_depth = color_type = None
    compression = filter_method = interlace = None
    idat = bytearray()
    palette: bytes | None = None
    saw_ihdr = False
    while pos < len(data):
        if pos + 12 > len(data):
            raise PNGError("truncated PNG chunk header")
        length = struct.unpack(">I", data[pos : pos + 4])[0]
        ctype = data[pos + 4 : pos + 8]
        if pos + 12 + length > len(data):
            raise PNGError(f"truncated PNG chunk {ctype!r}")
        payload = data[pos + 8 : pos + 8 + length]
        crc = struct.unpack(">I", data[pos + 8 + length : pos + 12 + length])[0]
        if (zlib.crc32(ctype + payload) & 0xFFFFFFFF) != crc:
            raise PNGError(f"CRC mismatch in chunk {ctype!r}")
        pos += 12 + length
        if ctype == b"IHDR":
            if saw_ihdr or length != 13:
                raise PNGError("invalid IHDR")
            saw_ihdr = True
            (
                width,
                height,
                bit_depth,
                color_type,
                compression,
                filter_method,
                interlace,
            ) = struct.unpack(">IIBBBBB", payload)
        elif ctype == b"PLTE":
            palette = payload
        elif ctype == b"IDAT":
            idat.extend(payload)
        elif ctype == b"IEND":
            break
    if not saw_ihdr:
        raise PNGError("missing IHDR")
    if width is None or height is None or width <= 0 or height <= 0:
        raise PNGError("invalid PNG dimensions")
    if bit_depth != 8:
        raise PNGError(f"unsupported PNG bit depth {bit_depth}; only 8")
    if compression != 0 or filter_method != 0 or interlace != 0:
        raise PNGError("unsupported PNG compression/filter/interlace")
    if color_type not in (0, 2, 3, 4, 6):
        raise PNGError(f"unsupported PNG color type {color_type}")
    channels = {0: 1, 2: 3, 3: 1, 4: 2, 6: 4}[color_type]
    if color_type == 3 and palette is None:
        raise PNGError("palette PNG without PLTE")
    try:
        raw = zlib.decompress(bytes(idat))
    except zlib.error as exc:
        raise PNGError(f"invalid PNG IDAT: {exc}") from exc
    stride = width * channels
    expected = height * (stride + 1)
    if len(raw) != expected:
        raise PNGError(f"PNG payload {len(raw)} bytes != expected {expected}")
    rows: list[bytes] = []
    prev = bytearray(stride)
    for row_idx in range(height):
        base = row_idx * (stride + 1)
        ftype = raw[base]
        line = bytearray(raw[base + 1 : base + 1 + stride])
        for x in range(stride):
            a = line[x - channels] if x >= channels else 0
            b = prev[x]
            c = prev[x - channels] if x >= channels else 0
            if ftype == 0:
                pass
            elif ftype == 1:
                line[x] = (line[x] + a) & 0xFF
            elif ftype == 2:
                line[x] = (line[x] + b) & 0xFF
            elif ftype == 3:
                line[x] = (line[x] + ((a + b) // 2)) & 0xFF
            elif ftype == 4:
                line[x] = (line[x] + _paeth(a, b, c)) & 0xFF
            else:
                raise PNGError(f"unsupported PNG filter {ftype}")
        rows.append(bytes(line))
        prev = line

    rgb = bytearray()
    for line in rows:
        if color_type == 0:
            for value in line:
                rgb.extend((value, value, value))
        elif color_type == 2:
            rgb.extend(line)
        elif color_type == 3:
            assert palette is not None
            for index in line:
                off = index * 3
                if off + 3 > len(palette):
                    raise PNGError(f"palette index {index} outside PLTE")
                rgb.extend(palette[off : off + 3])
        elif color_type == 4:
            for off in range(0, len(line), 2):
                value = line[off]
                rgb.extend((value, value, value))
        else:  # color_type == 6
            for off in range(0, len(line), 4):
                rgb.extend(line[off : off + 3])
    return PNGImage(width=width, height=height, rgb=bytes(rgb), color_type=color_type)


def load_png(path: str | Path) -> PNGImage:
    return decode_png_bytes(Path(path).read_bytes())


def _png_chunk(ctype: bytes, payload: bytes) -> bytes:
    return (
        struct.pack(">I", len(payload))
        + ctype
        + payload
        + struct.pack(">I", zlib.crc32(ctype + payload) & 0xFFFFFFFF)
    )


def encode_png_rgb(width: int, height: int, rgb: bytes) -> bytes:
    if width <= 0 or height <= 0:
        raise PNGError("PNG width/height must be positive")
    if len(rgb) != width * height * 3:
        raise PNGError(
            f"RGB length {len(rgb)} != {width}x{height}x3"
        )
    raw = bytearray()
    stride = width * 3
    for row in range(height):
        raw.append(0)  # filter: None
        raw.extend(rgb[row * stride : (row + 1) * stride])
    ihdr = struct.pack(">IIBBBBB", width, height, 8, 2, 0, 0, 0)
    return (
        PNG_SIGNATURE
        + _png_chunk(b"IHDR", ihdr)
        + _png_chunk(b"IDAT", zlib.compress(bytes(raw), 9))
        + _png_chunk(b"IEND", b"")
    )


def render_rgb(info: MapInfo, data: Sequence[int]) -> bytes:
    """Render OccupancyGrid data to RGB rows, top row first (Y flip)."""
    cleaned = validate_occupancy_data(info, data)
    out = bytearray()
    for v in range(info.height):
        j = info.height - 1 - v
        base = j * info.width
        for i in range(info.width):
            cls = classify_occupancy(cleaned[base + i])
            out.extend(CLASS_RGB[cls])
    return bytes(out)


def render_png_bytes(info: MapInfo, data: Sequence[int]) -> bytes:
    rgb = render_rgb(info, data)
    return encode_png_rgb(info.width, info.height, rgb)


def write_png(path: str | Path, info: MapInfo, data: Sequence[int]) -> None:
    Path(path).write_bytes(render_png_bytes(info, data))


def png_class_grid(png: PNGImage) -> tuple[int, ...]:
    """Classify every PNG pixel in display row-major order (top row first)."""
    expected = png.width * png.height
    out: list[int] = []
    for idx in range(expected):
        r, g, b = png.rgb[idx * 3 : idx * 3 + 3]
        out.append(classify_png_rgb(r, g, b))
    return tuple(out)


# ---------------------------------------------------------------------------
# Map YAML and static map loading
# ---------------------------------------------------------------------------


def _coerce_yaml_scalar(text: str) -> Any:
    value = text.strip()
    if not value:
        return ""
    lower = value.lower()
    if lower in ("true", "false"):
        return lower == "true"
    if value.startswith("[") and value.endswith("]"):
        try:
            return json.loads(value)
        except json.JSONDecodeError as exc:
            raise MapContractError(f"invalid inline YAML list {value!r}") from exc
    if re.fullmatch(r"[+-]?\d+", value):
        return int(value)
    try:
        return float(value)
    except ValueError:
        pass
    if (value.startswith('"') and value.endswith('"')) or (
        value.startswith("'") and value.endswith("'")
    ):
        return value[1:-1]
    return value


def parse_map_yaml_text(text: str) -> dict[str, Any]:
    """Parse the flat map_server YAML subset used by W2.57/W2.66.

    This intentionally does not use PyYAML: the map contract must remain
    importable in a plain Python 3 environment and must not guess missing
    geometry values.
    """
    out: dict[str, Any] = {}
    for lineno, raw in enumerate(text.splitlines(), start=1):
        line = raw.split("#", 1)[0].strip()
        if not line:
            continue
        if ":" not in line:
            raise MapContractError(f"map YAML line {lineno} has no ':'")
        key, value = line.split(":", 1)
        key = key.strip()
        if not key:
            raise MapContractError(f"map YAML line {lineno} has an empty key")
        out[key] = _coerce_yaml_scalar(value)
    return out


def load_map_yaml(path: str | Path) -> dict[str, Any]:
    yaml_path = Path(path).resolve()
    meta = parse_map_yaml_text(yaml_path.read_text(encoding="utf-8"))
    required = (
        "image",
        "resolution",
        "origin",
        "negate",
        "occupied_thresh",
        "free_thresh",
    )
    missing = [key for key in required if key not in meta]
    if missing:
        raise MapContractError(f"map YAML missing keys: {missing}")
    if not isinstance(meta["image"], str) or not meta["image"]:
        raise MapContractError("map YAML image must be a non-empty string")
    origin = meta["origin"]
    if not isinstance(origin, (list, tuple)) or len(origin) != 3:
        raise MapContractError("map YAML origin must have exactly 3 elements")
    meta["origin"] = tuple(_finite(v, f"origin[{idx}]") for idx, v in enumerate(origin))
    meta["resolution"] = _finite(meta["resolution"], "resolution")
    if meta["resolution"] <= 0:
        raise MapContractError("map YAML resolution must be > 0")
    if meta["negate"] not in (0, 1):
        raise MapContractError("map YAML negate must be 0 or 1")
    meta["occupied_thresh"] = _finite(meta["occupied_thresh"], "occupied_thresh")
    meta["free_thresh"] = _finite(meta["free_thresh"], "free_thresh")
    if not (0.0 <= meta["free_thresh"] < meta["occupied_thresh"] <= 1.0):
        raise MapContractError("map YAML thresholds are invalid")
    meta.setdefault("mode", "trinary")
    if meta["mode"] != "trinary":
        raise MapContractError(
            f"unsupported map mode {meta['mode']!r}; W2.66 contract is trinary"
        )
    image_path = (yaml_path.parent / meta["image"]).resolve()
    if not image_path.is_file():
        raise MapContractError(f"map image not found: {image_path}")
    meta["yaml_path"] = str(yaml_path)
    meta["image_path"] = str(image_path)
    return meta


@dataclass(frozen=True)
class StaticMap:
    info: MapInfo
    data: tuple[int, ...]
    pgm: PGMImage
    yaml_meta: dict[str, Any]
    yaml_path: str

    @property
    def map_id(self) -> str:
        return compute_map_id(self.info, self.data)

    def meta_json(self) -> dict[str, Any]:
        return make_meta_json(self.info, self.data)


def load_static_map(yaml_path: str | Path, *, stamp_ns: int = 0) -> StaticMap:
    meta = load_map_yaml(yaml_path)
    pgm = load_pgm(meta["image_path"])
    info = MapInfo(
        width=pgm.width,
        height=pgm.height,
        resolution=meta["resolution"],
        origin_x=meta["origin"][0],
        origin_y=meta["origin"][1],
        origin_yaw=meta["origin"][2],
        frame_id="map",
        stamp_ns=stamp_ns,
    )
    data = pgm_to_occupancy(
        pgm,
        negate=meta["negate"],
        occupied_thresh=meta["occupied_thresh"],
        free_thresh=meta["free_thresh"],
    )
    return StaticMap(
        info=info,
        data=data,
        pgm=pgm,
        yaml_meta=meta,
        yaml_path=str(Path(yaml_path).resolve()),
    )


# ---------------------------------------------------------------------------
# Map identity and metadata
# ---------------------------------------------------------------------------


def compute_map_id(info: MapInfo, data: Sequence[int]) -> str:
    """Content identity of an OccupancyGrid.

    The header carries every geometric field; the payload is one byte per cell
    (``-1`` is encoded as 255, which cannot collide with 0..100).  The stamp is
    deliberately excluded: a repeated publication of the same grid has the same
    ``map_id``.  Format is ``sha256:<16 lowercase hex>``.
    """
    cleaned = validate_occupancy_data(info, data)
    header = (
        "w266-occupancy-v1"
        f"|frame_id={info.frame_id}"
        f"|width={info.width}"
        f"|height={info.height}"
        f"|resolution={info.resolution:.9f}"
        f"|origin_x={info.origin_x:.9f}"
        f"|origin_y={info.origin_y:.9f}"
        f"|origin_yaw={info.origin_yaw:.9f}"
        f"|count={len(cleaned)}"
    )
    payload = bytes((value & 0xFF) for value in cleaned)
    digest = hashlib.sha256(header.encode("utf-8") + b"\n" + payload).hexdigest()
    return "sha256:" + digest[:16]


def make_meta_json(info: MapInfo, data: Sequence[int]) -> dict[str, Any]:
    """HTTP metadata derived only from the actual grid, never from defaults."""
    cleaned = validate_occupancy_data(info, data)
    sec, nanosec = divmod(info.stamp_ns, 1_000_000_000)
    return {
        "map_id": compute_map_id(info, cleaned),
        "frame_id": info.frame_id,
        "stamp": {"sec": int(sec), "nanosec": int(nanosec)},
        "stamp_ns": info.stamp_ns,
        "width": info.width,
        "height": info.height,
        "resolution": info.resolution,
        "origin": [info.origin_x, info.origin_y, info.origin_yaw],
        "encoding": "trinary",
        "occupancy": {
            "unknown": UNKNOWN,
            "free": FREE,
            "occupied": OCCUPIED,
            "lethal_threshold": OCCUPIED,
        },
        "display": {
            "y_flip": "v = height - 1 - j",
            "cell_center": "map cell (i,j) center -> display (i+0.5, height-j-0.5)",
        },
    }


# ---------------------------------------------------------------------------
# Goal validation
# ---------------------------------------------------------------------------


@dataclass(frozen=True)
class GoalValidation:
    ok: bool
    http_status: int
    reason: str
    map_id: str | None = None
    cell: tuple[int, int] | None = None
    clearance_m: float | None = None

    def to_dict(self) -> dict[str, Any]:
        return {
            "ok": self.ok,
            "http_status": self.http_status,
            "reason": self.reason,
            "map_id": self.map_id,
            "cell": list(self.cell) if self.cell is not None else None,
            "clearance_m": self.clearance_m,
        }


def validate_goal(
    info: MapInfo,
    data: Sequence[int],
    x: float,
    y: float,
    yaw: float | None = None,
    *,
    robot_radius: float = 0.22,
    safety_margin: float = 0.05,
    map_id_expected: str | None = None,
    current_map_id: str | None = None,
    unknown_policy: str = "reject",
    lethal_threshold: int = OCCUPIED,
    robot_xy: tuple[float, float] | None = None,
    min_goal_distance: float = 0.15,
) -> GoalValidation:
    """Validate a navigation goal against the same grid used for planning.

    HTTP semantics are part of the contract:

    * 200: valid FREE cell with enough clearance.
    * 409: caller's ``map_id`` does not match the current grid.
    * 422: non-finite, outside the grid, OCCUPIED, UNKNOWN, or too little
      clearance from blocked cells / the map boundary.
    """
    cleaned = validate_occupancy_data(info, data)
    actual_map_id = (
        current_map_id if current_map_id is not None else compute_map_id(info, cleaned)
    )
    if map_id_expected is not None and actual_map_id != map_id_expected:
        return GoalValidation(
            ok=False,
            http_status=409,
            reason="MAP_VERSION_MISMATCH",
            map_id=actual_map_id,
        )

    try:
        xf = _finite(x, "x")
        yf = _finite(y, "y")
        if yaw is not None:
            _finite(yaw, "yaw")
    except MapContractError as exc:
        return GoalValidation(
            ok=False,
            http_status=422,
            reason=f"NON_FINITE: {exc}",
            map_id=actual_map_id,
        )

    try:
        cell = map_to_cell(xf, yf, info)
    except MapOutOfBounds as exc:
        return GoalValidation(
            ok=False,
            http_status=422,
            reason=f"OUT_OF_BOUNDS: {exc}",
            map_id=actual_map_id,
        )

    i, j = cell
    goal_class = classify_occupancy(cleaned[j * info.width + i], lethal_threshold=lethal_threshold)
    if goal_class == OCCUPIED:
        return GoalValidation(
            ok=False,
            http_status=422,
            reason="GOAL_OCCUPIED",
            map_id=actual_map_id,
            cell=cell,
        )
    if goal_class == UNKNOWN and unknown_policy == "reject":
        return GoalValidation(
            ok=False,
            http_status=422,
            reason="GOAL_UNKNOWN",
            map_id=actual_map_id,
            cell=cell,
        )

    clearance = _finite(robot_radius, "robot_radius") + _finite(
        safety_margin, "safety_margin"
    )
    if clearance < 0:
        raise MapContractError("clearance must be >= 0")

    gx, gy = map_to_grid_xy(xf, yf, info)
    max_gx = info.width * info.resolution
    max_gy = info.height * info.resolution
    if (
        gx - clearance < -BOUND_EPS
        or gx + clearance > max_gx + BOUND_EPS
        or gy - clearance < -BOUND_EPS
        or gy + clearance > max_gy + BOUND_EPS
    ):
        return GoalValidation(
            ok=False,
            http_status=422,
            reason="CLEARANCE_MAP_BOUNDARY",
            map_id=actual_map_id,
            cell=cell,
            clearance_m=clearance,
        )

    # Treat every non-FREE cell whose rectangle is within the robot's circular
    # footprint as blocked.  Distance is computed in the grid frame, so origin
    # yaw does not change the result.
    r = info.resolution
    i0 = max(0, int(math.floor((gx - clearance) / r)))
    i1 = min(info.width - 1, int(math.floor((gx + clearance) / r)))
    j0 = max(0, int(math.floor((gy - clearance) / r)))
    j1 = min(info.height - 1, int(math.floor((gy + clearance) / r)))
    for jj in range(j0, j1 + 1):
        for ii in range(i0, i1 + 1):
            value = cleaned[jj * info.width + ii]
            if classify_occupancy(value, lethal_threshold=lethal_threshold) == FREE:
                continue
            nearest_x = min(max(gx, ii * r), (ii + 1) * r)
            nearest_y = min(max(gy, jj * r), (jj + 1) * r)
            distance = math.hypot(gx - nearest_x, gy - nearest_y)
            if distance <= clearance + 1e-12:
                return GoalValidation(
                    ok=False,
                    http_status=422,
                    reason=f"CLEARANCE: blocked cell ({ii}, {jj}) at {distance:.6f} m",
                    map_id=actual_map_id,
                    cell=cell,
                    clearance_m=clearance,
                )

    if robot_xy is not None:
        try:
            rx = _finite(robot_xy[0], "robot_x")
            ry = _finite(robot_xy[1], "robot_y")
        except (MapContractError, TypeError, IndexError) as exc:
            raise MapContractError(f"invalid robot_xy: {exc}") from exc
        min_distance = _finite(min_goal_distance, "min_goal_distance")
        distance = math.hypot(xf - rx, yf - ry)
        if distance < min_distance:
            return GoalValidation(
                ok=False,
                http_status=422,
                reason=f"TOO_CLOSE_TO_ROBOT: {distance:.6f} m < {min_distance} m",
                map_id=actual_map_id,
                cell=cell,
                clearance_m=clearance,
            )

    return GoalValidation(
        ok=True,
        http_status=200,
        reason="OK",
        map_id=actual_map_id,
        cell=cell,
        clearance_m=clearance,
    )


# ---------------------------------------------------------------------------
# PGM/PNG regression comparison
# ---------------------------------------------------------------------------


def compare_pgm_png(
    pgm: PGMImage,
    png: PNGImage,
    info: MapInfo,
    *,
    negate: int = 0,
    occupied_thresh: float = 0.65,
    free_thresh: float = 0.196,
) -> dict[str, Any]:
    """Compare the navigation grid with the rendered PNG, with and without flip.

    The correct comparison applies the display-row Y flip:
    PNG row ``v`` must be compared with PGM row ``H - 1 - v``.  The no-flip
    comparison is retained precisely to reproduce the historical 808-cell
    false difference.
    """
    if pgm.width != info.width or pgm.height != info.height:
        raise MapContractError("PGM dimensions do not match MapInfo")
    if png.width != info.width or png.height != info.height:
        raise MapContractError("PNG dimensions do not match MapInfo")

    class _Stats:
        def __init__(self) -> None:
            self.mismatch = 0
            self.pairs: Counter[tuple[int, int]] = Counter()

    no_flip = _Stats()
    flip = _Stats()
    pgm_counts: Counter[int] = Counter()
    png_counts: Counter[int] = Counter()

    for v in range(info.height):
        for i in range(info.width):
            png_cls = classify_png_rgb(*png.rgb[(v * info.width + i) * 3 : (v * info.width + i) * 3 + 3])
            png_counts[png_cls] += 1
            pgm_same = classify_pgm_value(
                pgm.pixels[v * info.width + i],
                maxval=pgm.maxval,
                negate=negate,
                occupied_thresh=occupied_thresh,
                free_thresh=free_thresh,
            )
            pgm_flipped = classify_pgm_value(
                pgm.pixels[(info.height - 1 - v) * info.width + i],
                maxval=pgm.maxval,
                negate=negate,
                occupied_thresh=occupied_thresh,
                free_thresh=free_thresh,
            )
            pgm_counts[pgm_flipped] += 1
            if png_cls != pgm_same:
                no_flip.mismatch += 1
                no_flip.pairs[(png_cls, pgm_same)] += 1
            if png_cls != pgm_flipped:
                flip.mismatch += 1
                flip.pairs[(png_cls, pgm_flipped)] += 1

    def _pair_dict(pairs: Counter[tuple[int, int]]) -> dict[str, int]:
        return {
            f"{CLASS_NAMES[a]}->{CLASS_NAMES[b]}": count
            for (a, b), count in sorted(pairs.items())
        }

    def _count_dict(counts: Counter[int]) -> dict[str, int]:
        return {CLASS_NAMES[key]: counts[key] for key in (FREE, UNKNOWN, OCCUPIED)}

    return {
        "total": info.cell_count,
        "no_flip_mismatch": no_flip.mismatch,
        "no_flip_pairs": _pair_dict(no_flip.pairs),
        "flip_mismatch": flip.mismatch,
        "flip_pairs": _pair_dict(flip.pairs),
        "pgm_counts": _count_dict(pgm_counts),
        "png_counts": _count_dict(png_counts),
        "colors": {CLASS_NAMES[key]: list(rgb) for key, rgb in CLASS_RGB.items()},
    }


# ---------------------------------------------------------------------------
# CLI: inspect, regression, validate
# ---------------------------------------------------------------------------


def _cmd_info(args: argparse.Namespace) -> int:
    static_map = load_static_map(args.yaml)
    payload = {
        "yaml": static_map.yaml_path,
        "yaml_meta": {
            key: static_map.yaml_meta[key]
            for key in ("image", "mode", "resolution", "origin", "negate", "occupied_thresh", "free_thresh")
        },
        "map": static_map.meta_json(),
        "class_counts": dict(
            Counter(CLASS_NAMES[value] for value in static_map.data)
        ),
    }
    print(json.dumps(payload, indent=2, ensure_ascii=False))
    return 0


def _cmd_regression(args: argparse.Namespace) -> int:
    static_map = load_static_map(args.yaml)
    png_path = Path(args.png) if args.png else Path(static_map.yaml_meta["image_path"]).with_suffix(".png")
    png = load_png(png_path)
    result = compare_pgm_png(
        static_map.pgm,
        png,
        static_map.info,
        negate=static_map.yaml_meta["negate"],
        occupied_thresh=static_map.yaml_meta["occupied_thresh"],
        free_thresh=static_map.yaml_meta["free_thresh"],
    )
    result.update(
        {
            "yaml": static_map.yaml_path,
            "pgm": static_map.yaml_meta["image_path"],
            "png": str(png_path),
            "map_id": static_map.map_id,
        }
    )
    print(json.dumps(result, indent=2, ensure_ascii=False))
    return 0 if result["flip_mismatch"] == 0 else 1


def _cmd_validate(args: argparse.Namespace) -> int:
    static_map = load_static_map(args.yaml)
    result = validate_goal(
        static_map.info,
        static_map.data,
        args.x,
        args.y,
        args.yaw,
        robot_radius=args.robot_radius,
        safety_margin=args.safety_margin,
        map_id_expected=args.map_id,
        unknown_policy=args.unknown_policy,
    )
    print(json.dumps(result.to_dict(), indent=2, ensure_ascii=False))
    return 0 if result.ok else 1


def main(argv: Sequence[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="W2.66 map contract CLI")
    sub = parser.add_subparsers(dest="command", required=True)

    p_info = sub.add_parser("info", help="print map metadata and class counts")
    p_info.add_argument("yaml")
    p_info.set_defaults(func=_cmd_info)

    p_reg = sub.add_parser("regression", help="compare PGM with PNG (flip/no-flip)")
    p_reg.add_argument("yaml")
    p_reg.add_argument("--png", default=None)
    p_reg.set_defaults(func=_cmd_regression)

    p_val = sub.add_parser("validate", help="validate one goal")
    p_val.add_argument("yaml")
    p_val.add_argument("x", type=float)
    p_val.add_argument("y", type=float)
    p_val.add_argument("--yaw", type=float, default=None)
    p_val.add_argument("--map-id", default=None)
    p_val.add_argument("--robot-radius", type=float, default=0.22)
    p_val.add_argument("--safety-margin", type=float, default=0.05)
    p_val.add_argument("--unknown-policy", choices=("reject", "allow"), default="reject")
    p_val.set_defaults(func=_cmd_validate)

    args = parser.parse_args(argv)
    return int(args.func(args))


if __name__ == "__main__":
    sys.exit(main())

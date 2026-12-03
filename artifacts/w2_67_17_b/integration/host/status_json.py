"""JSON-safe status normalisation and station pose gate (no ROS imports).

`atomic_json` verifies its own round-trip; a tuple or a non-string mapping key
inside the live status dict makes `json.loads(text) != value`, which raises
`ValueError: evidence serialization mismatch` and kills the patrol worker
exactly when the mission ends.  These helpers normalise a status value before
it is written and decide whether the robot still stands on a station anchor.
"""

import math


def json_safe(value):
    """Return a value that survives a json.dumps/loads round-trip unchanged."""
    if isinstance(value, dict):
        return {(key if isinstance(key, str) else str(key)): json_safe(item)
                for key, item in value.items()}
    if isinstance(value, (list, tuple, set, frozenset)):
        return [json_safe(item) for item in value]
    if isinstance(value, float):
        return value if math.isfinite(value) else None
    if isinstance(value, (str, int, bool)) or value is None:
        return value
    return str(value)


def roundtrip_ok(value):
    """True when `value` is already exactly representable as JSON."""
    import json
    try:
        return json.loads(json.dumps(value, ensure_ascii=False, allow_nan=False)) == value
    except (TypeError, ValueError):
        return False


def wrap(angle):
    return (angle + math.pi) % (2 * math.pi) - math.pi


def on_station(pose, target, tolerance_m=0.15, tolerance_yaw=0.18):
    """Whether `pose` still satisfies the observation anchor for `target`.

    `pose` is the operator's map-frame sample ({x, y, yaw} in metres/radians),
    `target` is (x, y, yaw|None).  A 0.15 m / 0.18 rad bound is the same bound
    the observation window uses to accept a frame, so a pose that fails here
    cannot produce decidable frames either.
    """
    try:
        x, y = float(pose["x"]), float(pose["y"])
        yaw = float(pose["yaw"])
        tx, ty = float(target[0]), float(target[1])
        tyaw = None if target[2] is None else float(target[2])
    except (KeyError, TypeError, ValueError, IndexError):
        return False
    if not all(math.isfinite(v) for v in (x, y, yaw, tx, ty)):
        return False
    if math.hypot(x - tx, y - ty) > float(tolerance_m):
        return False
    return tyaw is None or abs(wrap(yaw - tyaw)) <= float(tolerance_yaw)

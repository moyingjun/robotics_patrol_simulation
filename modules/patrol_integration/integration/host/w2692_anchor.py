#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""W2.69.2 S4 fix — decide whether a window may open at a station anchor.

Live finding (run w26717b_20261205T022550_40e17d63, S4): a PAUSE inside a
*backup* observation window cancels the in-flight goal.  On resume the engine
re-opens the station's primary window from the backup viewpoint, where every
frame fails the 0.15 m / 0.18 rad anchor gate (`anchor_frames=0`), the station
degrades to OBS_EVIDENCE_INSUFFICIENT, and the mission ends INCOMPLETE — a
pause silently converted into an evidence failure.

The engine's tolerant path re-acquires the anchor once at station entry, but
the retry loop inside the W2.60 engine re-calls `driver.observe()` directly,
so a post-pause retry never re-drives.  This module decides, from plain
values, whether the driver must re-drive to the station's own pose before the
next window; `PatrolDriver.observe()` acts on it.  The re-drive itself is the
frozen preview → confirm → operator chain (`reacquire_station`), and it never
runs while the operator holds the controller or STOP/PAUSE is active.

Pure function: no ROS, no file access, unit-tested in tests/test_w2692.py.
"""
from __future__ import annotations

import math

ON_ANCHOR = "ON_ANCHOR"
REDRIVE = "REDRIVE"
DEFER = "DEFER"          # cannot act (busy / operator / intent): engine decides
NO_ANCHOR = "NO_ANCHOR"  # route has no pose for this station

TOLERANCE_M = 0.15
TOLERANCE_YAW = 0.18


def anchor_decision(*, anchor, pose, navigation_idle, stopped, paused):
    """Return one of ON_ANCHOR / REDRIVE / DEFER / NO_ANCHOR.

    `anchor`   : (x, y, yaw|None) or None
    `pose`     : {"x", "y", "yaw"} or None (the operator's own map sample)
    The tolerances are the same ones `select_window` applies to a frame, so a
    pose that passes here can actually produce accepted frames.
    """
    if anchor is None:
        return NO_ANCHOR
    if stopped or paused:
        return DEFER
    if not navigation_idle:
        return DEFER
    if not isinstance(pose, dict):
        return DEFER
    try:
        x, y, yaw = float(pose["x"]), float(pose["y"]), float(pose["yaw"])
        tx, ty = float(anchor[0]), float(anchor[1])
        tyaw = None if anchor[2] is None else float(anchor[2])
    except (KeyError, TypeError, ValueError, IndexError):
        return DEFER
    if not all(math.isfinite(v) for v in (x, y, yaw, tx, ty)):
        return DEFER
    if math.hypot(x - tx, y - ty) > TOLERANCE_M:
        return REDRIVE
    if tyaw is not None:
        delta = (yaw - tyaw + math.pi) % (2 * math.pi) - math.pi
        if abs(delta) > TOLERANCE_YAW:
            return REDRIVE
    return ON_ANCHOR

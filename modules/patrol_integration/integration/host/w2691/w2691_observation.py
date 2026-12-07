#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""W2.69.1 candidate — observation-window taxonomy, backup admission, evidence.

Pure functions only: no ROS, no cv2, no scene imports.  The LIVE worker can
call these, and the offline tests exercise every branch with plain dicts.

Design notes
------------
* The baseline `patrol_worker._observe()` sets `out.ok` from window mechanics
  (duration, frame count, raw count, vision health).  That verdict says
  nothing about *why* a window failed, and `observe()` returns immediately
  when it is false, so a recoverable failure never reaches the backup
  decision.  This module names the failure classes and decides admission.
* STOP / PAUSE are never "recoverable": they are operator intent, not
  evidence problems.  Only evidence-quality failures may open a backup.
* Evidence accounting is a before/after snapshot of the unresolved set, so
  every backup can be explained ("what did this change?").
"""
from __future__ import annotations

# Window verdicts (ordered from "good" to "operator intent").
OK = "OK"
SHORT_WINDOW = "SHORT_WINDOW"            # time window did not complete
NO_DECIDABLE_FRAMES = "NO_DECIDABLE_FRAMES"   # frames exist but none usable
INSUFFICIENT_FRAMES = "INSUFFICIENT_FRAMES"   # below policy.min_frames
INSUFFICIENT_RAW = "INSUFFICIENT_RAW"         # below policy.min_raw
VISION_STALE = "VISION_STALE"            # perception heartbeat too old
TF_POSE_INVALID = "TF_POSE_INVALID"      # raw frames exist, none passed the pose gate
STOPPED = "STOPPED"                      # operator STOP latched
PAUSED = "PAUSED"                        # operator pause

RECOVERABLE = frozenset({SHORT_WINDOW, NO_DECIDABLE_FRAMES, INSUFFICIENT_FRAMES})
OPERATOR_INTENT = frozenset({STOPPED, PAUSED})
# W2.69.2 F5.1-C: a sensor-side failure (perception heartbeat dead, no raw
# frames written) is not a viewpoint problem.  Moving to a backup pose would
# spend a navigation leg and still collect nothing, so these retry the window
# in place and let the engine's own vision-recovery path run.  A TF/pose
# failure is fixed by re-driving to the anchor (the engine's reacquire path),
# not by looking from a different place.
SENSOR_FAULT = frozenset({VISION_STALE, INSUFFICIENT_RAW})
NO_MOVE = SENSOR_FAULT | {TF_POSE_INVALID}

# Backup termination reasons (the `reason` field is free text in the baseline).
TERM_ALL_CONFIRMED = "ALL_CONFIRMED"
TERM_NO_GAIN = "NO_GAIN"
TERM_CANDIDATES_EXHAUSTED = "CANDIDATES_EXHAUSTED"
TERM_NAV_UNREACHABLE = "NAV_UNREACHABLE"
TERM_STOPPED = "STOPPED"
TERM_PAUSED = "PAUSED"
TERM_BUDGET = "BUDGET_EXHAUSTED"
TERM_SENSOR_FAULT = "SENSOR_FAULT_NO_MOVE"


# W2.69.2 F5.1-C: the six operator-facing failure categories.  The verdict
# names what happened mechanically; this maps it to what the report shows.
FAILURE_CLASS = {
    OK: "OK",
    STOPPED: "OPERATOR_STOP",
    PAUSED: "OPERATOR_PAUSE",
    VISION_STALE: "SYSTEMIC_VISION",
    INSUFFICIENT_RAW: "CAMERA_NO_FRAMES",
    "TF_POSE_INVALID": "TF_POSE_INVALID",
    INSUFFICIENT_FRAMES: "INCOMPLETE_WINDOW",
    SHORT_WINDOW: "INCOMPLETE_WINDOW",
    NO_DECIDABLE_FRAMES: "NO_DECIDABLE_FRAMES",
}


def failure_class(verdict):
    """Report-side class for one window verdict (unknown verdicts pass through)."""
    return FAILURE_CLASS.get(verdict, verdict)


def classify_window(*, stopped=False, paused=False, window_complete=True,
                    frames=0, raw_saved=0, min_frames=8, min_raw=1,
                    vision_ok=True, decidable_slots=0):
    """Name the failure class of a primary observation window.

    Precedence is deliberate: operator intent first, then vision health, then
    the mechanical checks in the order the baseline evaluates them.
    """
    if stopped:
        return STOPPED
    if paused:
        return PAUSED
    if not vision_ok:
        return VISION_STALE
    if not window_complete:
        return SHORT_WINDOW
    if raw_saved < min_raw:
        return INSUFFICIENT_RAW
    if frames <= 0:
        # Raw images were captured, but none passed the image-time TF / anchor
        # gate: the camera works and the pose does not.
        return TF_POSE_INVALID
    if frames < min_frames:
        return INSUFFICIENT_FRAMES
    if decidable_slots <= 0:
        return NO_DECIDABLE_FRAMES
    return OK


def backup_admission(verdict, *, unresolved_slots, candidates_left=0):
    """May a backup observation be attempted after this window verdict?

    Returns (allowed, reason).  The baseline only ever reached the backup path
    when the window was OK, which silently dropped every recoverable failure.
    """
    if verdict in OPERATOR_INTENT:
        return False, verdict
    if verdict in SENSOR_FAULT:
        return False, TERM_SENSOR_FAULT
    if verdict in NO_MOVE:
        return False, verdict
    if verdict not in RECOVERABLE and verdict != OK:
        return False, verdict
    if not unresolved_slots:
        return False, TERM_ALL_CONFIRMED
    if candidates_left <= 0:
        return False, TERM_CANDIDATES_EXHAUSTED
    if verdict == OK:
        return True, "UNRESOLVED_SLOTS"
    # Recoverable failure: a backup is worth one attempt only if a candidate
    # actually promises evidence; the caller must check gain before moving.
    return True, "RECOVERABLE_FAILURE"


def score_summary(gains):
    """Small helper: rank candidate lists deterministically.

    `gains` items are dicts with at least {"gain": int, "distance_m": float,
    "yaw_delta_rad": float, "pose_id": str}.  Higher gain wins; ties prefer a
    closer pose, then a smaller yaw change, then lexicographic pose_id so the
    choice is reproducible across runs and machines.
    """
    def key(item):
        return (-int(item.get("gain", 0)),
                float(item.get("distance_m", 1e9)),
                abs(float(item.get("yaw_delta_rad", 0.0))),
                str(item.get("pose_id", "")))
    return sorted(gains, key=key)


def evidence_record(*, run_id, task_id, station, trigger, before, after,
                    used, termination):
    """Explain one backup episode: why, where, what changed, why it stopped."""
    before_set = set(before)
    after_set = set(after)
    return {
        "run_id": run_id,
        "task_id": task_id,
        "station": station,
        "trigger_reason": trigger,
        "unresolved_slots": sorted(before_set),
        "candidate_viewpoints": [row.get("pose_id") for row in used],
        "selected_viewpoint": next((row.get("pose_id") for row in used
                                    if row.get("reached")), None),
        "navigation_result": [{k: row.get(k) for k in
                               ("pose_id", "reached", "nav_status", "reason")}
                              for row in used],
        "observation_duration_sim": [row.get("duration_sim") for row in used],
        "newly_confirmed_slots": sorted(before_set - after_set),
        "remaining_unknown_slots": sorted(after_set),
        "termination_reason": termination,
    }

"""Run-scoped STOP state and evidence checks. No ROS or Gazebo imports."""

from __future__ import annotations

import json
import math
import os
import threading
import uuid
from datetime import datetime, timezone
from pathlib import Path

ACTIVE = {1, 2, 3}
CANCELED = 5
QUIET_SECONDS = 2.0
ODOM_LINEAR = 0.01
ODOM_ANGULAR = 0.02
GT_RADIUS = 0.01  # Candidate GT acceptance limit, metres.
GT_YAW = 0.04  # Candidate GT acceptance limit, radians.
MAX_GAP = 0.75  # Maximum permitted wall-time gap in either evidence stream.
# W2.67-06R1: GT is sampled by one `gz topic` subprocess per sample (~0.5-0.8 s
# cadence, occasional 0.65 s timeouts). Reusing MAX_GAP for GT discarded valid
# quiet windows; odom stays on the strict 0.75 s continuity limit.
GT_MAX_GAP = 2.5


def utc_now():
    return datetime.now(timezone.utc).isoformat()


def read_state(run_dir):
    path = Path(run_dir) / "control" / "stop_state.json"
    try:
        state = json.loads(path.read_text(encoding="utf-8"))
        if state.get("state") in {"STOP_REQUESTED", "STOPPING", "STOPPED", "STOP_FAILED"}:
            return state
        raise ValueError("invalid stop state")
    except FileNotFoundError:
        return None
    except (OSError, ValueError, AttributeError) as exc:
        return {"state": "STOP_FAILED", "reason": f"stop journal unreadable: {exc}"}


def write_record(path, record):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    temp = path.with_name(f".{path.name}.{uuid.uuid4().hex}.tmp")
    try:
        temp.write_text(json.dumps(record, ensure_ascii=False, indent=2, allow_nan=False) + "\n",
                        encoding="utf-8")
        os.replace(temp, path)
    finally:
        temp.unlink(missing_ok=True)


def stop_outcome(navigation, teardown):
    if navigation.get("ok") is not True:
        return False, navigation.get("error") or "navigation_stop_unconfirmed"
    if teardown.get("ok") is not True:
        return False, teardown.get("error") or "staged_teardown_incomplete"
    return True, "confirmed"


def cancel_reply_error(goal_id, code, canceling):
    if code != 0:
        return f"cancel_rejected:{goal_id or 'all'}:return_code={code}"
    if goal_id and goal_id not in canceling:
        return f"cancel_uuid_not_acknowledged:{goal_id}"
    return None


def quiet_evidence(start, odom, gt):
    """Inputs are the contiguous post-cancel ROS/Gazebo evidence windows."""
    if len(odom) < 2 or len(gt) < 2:
        return None
    common_start = max(start, odom[0][0], gt[0][0])
    common_end = min(odom[-1][0], gt[-1][0])
    if common_end - common_start < QUIET_SECONDS:
        return None
    x0, y0, yaw0 = gt[0][1:]
    displacement = max(math.hypot(x - x0, y - y0) for _, x, y, _ in gt)
    yaw_delta = max(abs(math.remainder(yaw - yaw0, math.tau)) for _, _, _, yaw in gt)
    if displacement >= GT_RADIUS or yaw_delta >= GT_YAW:
        return None
    return {
        "window_s": common_end - common_start,
        "gt_max_displacement_m": displacement,
        "gt_final_displacement_m": math.hypot(gt[-1][1] - x0, gt[-1][2] - y0),
        "gt_max_yaw_delta_rad": yaw_delta,
        "odom_samples": len(odom),
        "gt_samples": len(gt),
    }


class QuietWindow:
    def __init__(self):
        self.since = 0.0
        self.odom = []
        self.gt = []
        self.last_stamp = None

    def reset(self, now):
        self.since = now
        self.odom.clear()
        self.gt.clear()

    def on_odom(self, now, stamp, linear, angular):
        if self.last_stamp is not None and stamp <= self.last_stamp:
            self.reset(now)
        self.last_stamp = stamp
        if not (linear < ODOM_LINEAR and angular < ODOM_ANGULAR):
            self.reset(now)
            return
        if self.odom and now - self.odom[-1][0] > MAX_GAP:
            self.reset(now)
        if now >= self.since:
            self.odom.append((now, linear, angular))

    def on_gt(self, now, pose):
        if now < self.since:
            return
        sample = (pose["x"], pose["y"], pose["yaw_rad"])
        if not all(math.isfinite(value) for value in sample):
            self.reset(now)
            return
        if self.gt:
            first, last = self.gt[0], self.gt[-1]
            dx, dy = sample[0] - first[1], sample[1] - first[2]
            yaw_delta = abs(math.remainder(sample[2] - first[3], math.tau))
            if now - last[0] > GT_MAX_GAP or math.hypot(dx, dy) >= GT_RADIUS or yaw_delta >= GT_YAW:
                self.reset(now)
        self.gt.append((now, *sample))

    def confirm(self, now):
        if not self.odom or not self.gt:
            return None
        if now - self.odom[-1][0] > MAX_GAP or now - self.gt[-1][0] > GT_MAX_GAP:
            self.reset(now)
            return None
        return quiet_evidence(self.since, self.odom, self.gt)


class StopControl:
    """One STOP attempt per run, shared by HTTP threads and refreshes."""

    def __init__(self, run_dir, execute):
        self.run_dir = Path(run_dir)
        self.path = self.run_dir / "control" / "stop_state.json"
        self.execute = execute
        self.lock = threading.Lock()
        self.worker = None
        self.latched = read_state(run_dir)
        if self.latched and self.latched["state"] in {"STOP_REQUESTED", "STOPPING"}:
            self._update(self.latched, "STOP_FAILED", reason="previous_stop_interrupted")

    def _update(self, record, state, **details):
        value = {**record, **details, "state": state, "updated_utc": utc_now()}
        write_record(self.path, value)
        self.latched = value
        return dict(value)

    def _run(self, record):
        try:
            with self.lock:
                self._update(record, "STOPPING")
            result = self.execute()
            ok, reason = stop_outcome(result.get("cancel") or {}, result.get("teardown") or {})
        except Exception as exc:
            ok, reason, result = False, f"stop_worker_failed: {exc}", {}
        with self.lock:
            try:
                self._update(record, "STOPPED" if ok else "STOP_FAILED", reason=reason,
                             evidence=result)
            except OSError as exc:
                self.latched = {**record, "state": "STOP_FAILED",
                                "reason": f"stop journal write failed: {exc}"}

    def snapshot(self):
        with self.lock:
            return dict(self.latched) if self.latched else None

    def request(self, run_id):
        with self.lock:
            if self.latched:
                return dict(self.latched)
            record = {"run_id": run_id, "request_id": uuid.uuid4().hex,
                      "requested_utc": utc_now()}
            try:
                state = self._update(record, "STOP_REQUESTED")
                self.worker = threading.Thread(target=self._run, args=(record,), daemon=True)
                self.worker.start()
                return state
            except (OSError, RuntimeError) as exc:
                reason = f"stop_request_failed: {exc}"
                try:
                    return self._update(record, "STOP_FAILED", reason=reason)
                except OSError:
                    self.latched = {**record, "state": "STOP_FAILED", "reason": reason}
                    return dict(self.latched)


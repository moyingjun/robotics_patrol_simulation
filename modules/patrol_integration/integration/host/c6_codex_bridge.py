#!/usr/bin/env python3
"""Host-side C6 integration bridge around the Codex ROS 2 TelemetryCollector.

The collector (the accepted
``ros_telemetry/workstreams/ros_telemetry/telemetry_collector.py``) is the only ROS
subscriber.  It is imported in place (never copied or rewritten) so its
``SHA256SUMS.txt`` baseline stays authoritative.  This bridge runs in the same
isolated network/mount namespace as the C5 stack, imports the collector, and
converts its bounded snapshots into the atomic layer files the workbench serves:

  scan.json / plan.json / mppi.json / costmap_*.json / map.json /
  latest.json / diagnostics.json

It never creates a publisher, service or action client.  All geometry that is
not already in ``map`` is transformed through the actual TF chain carried by
the collector's /tf and /tf_static events, at the message timestamp (nearest
sample within a documented tolerance; static edges are stamp-independent).
No pose substitution is used for historical scan/path timestamps.

Bounded output:
  * collector events are drained in small batches (<=128) every 200 ms;
  * files are written only when the source sequence changes, with per-layer
    write guards (scan/mppi 0.2 s, costmaps 0.4/1.5 s);
  * atomic temp-file replace, no append logs, no whole-map retransmission.
"""
from __future__ import annotations

import base64
from collections import defaultdict, deque
from datetime import datetime
import hashlib
import json
import math
import os
from pathlib import Path
import signal
import sys
import time
import zlib

HERE = Path(__file__).resolve().parent
# The accepted collector lives with the W2.67-16 workstream.  B never vendors
# or rewrites it: the canonical directory is imported in place so the original
# SHA256SUMS.txt remains the one hash baseline.
CODEX_RELATIVE = Path("ros_telemetry") / "workstreams" / "ros_telemetry"


def resolve_collector_dir(here=None):
    """Return the existing read-only W2.67-16 Codex telemetry directory."""
    here = Path(here).resolve() if here is not None else HERE
    parents = here.parents
    if len(parents) < 3:
        raise FileNotFoundError(
            f"cannot derive the artifacts root from {here}")
    codex = (parents[2] / CODEX_RELATIVE).resolve()
    required = (codex / "telemetry_collector.py", codex / "SHA256SUMS.txt")
    missing = [str(path) for path in required if not path.is_file()]
    if missing:
        raise FileNotFoundError(
            "canonical W2.67-16 Codex telemetry dependency is missing: "
            + ", ".join(missing))
    return codex


CODEX = resolve_collector_dir()


def load_collector(codex_dir=None):
    """Import the collector from the canonical directory, creating no ROS node."""
    codex = Path(codex_dir if codex_dir is not None else CODEX).resolve()
    collector = codex / "telemetry_collector.py"
    if not collector.is_file():
        raise FileNotFoundError(f"telemetry collector not found: {collector}")
    if str(codex) not in sys.path:
        sys.path.insert(0, str(codex))
    from telemetry_collector import TelemetryCollector
    return TelemetryCollector


SCHEMA = "w26715.c6.telemetry.1"
LAYER = "w26715.c6.layer.1"
PLAN_TOPIC = "/w213a/executed_plan"
MPPI_TOPIC = "/optimal_trajectory"
TF_TOL_NS = 400_000_000           # 0.4 s; every lookup records its own age
TF_TOL_FAST_NS = 600_000_000
COSTMAP_WRITE_GUARD = {"local": 0.35, "global": 1.4}
SCAN_WRITE_GUARD = 0.15
MPPI_WRITE_GUARD = 0.18


def wall():
    return time.time()


def clamp_angle(value):
    while value > math.pi:
        value -= 2.0 * math.pi
    while value < -math.pi:
        value += 2.0 * math.pi
    return value


def quat_yaw(row):
    x = float(row.get("x") or 0.0)
    y = float(row.get("y") or 0.0)
    z = float(row.get("z") or 0.0)
    w = float(row.get("w") or 0.0)
    norm = math.hypot(x, y, z, w)
    if not math.isfinite(norm) or norm == 0.0:
        return 0.0
    x, y, z, w = x / norm, y / norm, z / norm, w / norm
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def iso_epoch(value):
    try:
        return datetime.fromisoformat(str(value).replace("Z", "+00:00")).timestamp()
    except (TypeError, ValueError):
        return None


def head_mm(value):
    return int(round(float(value) * 1000.0))


def head_urad(value):
    return int(round(float(value) * 1_000_000.0))


def matrix(x, y, yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return (c, s, x, y, yaw)


def compose(a, b):
    """a * b in 2-D homogeneous coordinates."""
    ca, sa, ax, ay, ayaw = a
    cb, sb, bx, by, byaw = b
    return (ca * cb - sa * sb,
            sa * cb + ca * sb,
            ax + ca * bx - sa * by,
            ay + sa * bx + ca * by,
            clamp_angle(ayaw + byaw))


def inverse(a):
    c, s, x, y, yaw = a
    return (c, s, -(c * x + s * y), -(-s * x + c * y), -yaw)


IDENTITY = (1.0, 0.0, 0.0, 0.0, 0.0)


class TfCache:
    """Small timestamped TF graph fed by the collector's /tf events."""

    def __init__(self):
        self.edges = {}                  # (parent, child) -> list[(stamp_ns, mat)]
        self.updated = 0.0

    def add_event(self, event, static=False):
        payload = event.get("payload") or {}
        rows = payload.get("transforms") or []
        for row in rows:
            parent = row.get("frame_id")
            child = row.get("child_frame_id")
            if not parent or not child:
                continue
            stamp = 0 if static else int(row.get("stamp_ns") or 0)
            if not static and stamp <= 0:
                continue
            translation = row.get("translation") or {}
            rotation = row.get("rotation") or {}
            x = float(translation.get("x") or 0.0)
            y = float(translation.get("y") or 0.0)
            sample = (stamp, matrix(x, y, quat_yaw(rotation)))
            if static:
                self.edges[(parent, child)] = [sample]
                continue
            bucket = self.edges.setdefault((parent, child), [])
            if bucket and bucket[-1][0] == stamp:
                bucket[-1] = sample
            else:
                bucket.append(sample)
                bucket.sort(key=lambda row: row[0])
            # Timestamped history is bounded; static edges hold one sample.
            if len(bucket) > 240:
                del bucket[:len(bucket) - 240]
            self.updated = wall()

    def _sample(self, key, stamp, tolerance):
        rows = self.edges.get(key)
        if not rows:
            return None
        for sample in rows:
            if sample[0] == 0:          # /tf_static is timeless
                return sample
        if stamp <= 0:
            # Never substitute the newest transform for a message without a
            # usable timestamp; the caller records this as a skipped sample.
            return None
        best = min(rows, key=lambda row: abs(row[0] - stamp))
        if abs(best[0] - stamp) > tolerance:
            return None
        return best

    def lookup(self, target, source, stamp_ns, tolerance=TF_TOL_NS):
        """Transform target <- source at stamp_ns, with per-edge age."""
        if not target or not source:
            return None
        if target == source:
            return (0.0, 0.0, 0.0, 0)
        adjacency = defaultdict(list)
        for parent, child in self.edges:
            adjacency[parent].append((child, (parent, child), False))
            adjacency[child].append((parent, (parent, child), True))
        queue = deque([(target, IDENTITY, 0)])
        visited = {target}
        while queue:
            node, current, max_age = queue.popleft()
            for neighbour, key, flipped in adjacency.get(node, ()):
                if neighbour in visited:
                    continue
                sample = self._sample(key, stamp_ns, tolerance)
                if sample is None:
                    continue
                stamp, mat = sample
                if flipped:
                    mat = inverse(mat)
                combined = compose(current, mat)
                age = max(max_age, 0 if stamp == 0 else abs(stamp - stamp_ns))
                if neighbour == source:
                    return (combined[2], combined[3], combined[4], int(age / 1_000_000))
                visited.add(neighbour)
                queue.append((neighbour, combined, age))
        return None

    def table(self):
        latest = 0
        for rows in self.edges.values():
            for stamp, _ in rows:
                latest = max(latest, stamp)
        out = {}
        for target, source in (("map", "odom"), ("odom", "base_footprint"),
                               ("base_footprint", "base_link"),
                               ("base_link", "base_scan"),
                               ("base_link", "camera_link"),
                               ("map", "base_link")):
            anchor = self.lookup(target, source, latest, 10 ** 18) if latest else None
            out[f"{target}->{source}"] = (
                {"x_mm": head_mm(anchor[0]), "y_mm": head_mm(anchor[1]),
                 "yaw_urad": head_urad(anchor[2]), "age_ms": anchor[3]}
                if anchor else None)
        return out


def verify_codex_manifest(codex_dir=None):
    rows, failures = {}, []
    codex = Path(codex_dir if codex_dir is not None else CODEX).resolve()
    path = codex / "SHA256SUMS.txt"
    if not path.is_file():
        return {"ok": False, "failures": [f"missing_manifest:{path}"],
                "collector_sha256": None, "messages_sha256": None,
                "manifest": str(path)}
    for line in path.read_text(encoding="utf-8").splitlines():
        line = line.strip()
        if not line:
            continue
        digest, _, name = line.partition("  ")
        name = name.strip().lstrip("./")
        target = codex / name
        if not target.is_file():
            failures.append(f"missing:{name}")
            continue
        actual = hashlib.sha256(target.read_bytes()).hexdigest()
        rows[name] = actual
        if actual != digest:
            failures.append(f"sha256:{name}")
    return {"ok": not failures, "failures": failures,
            "collector_sha256": rows.get("telemetry_collector.py"),
            "messages_sha256": rows.get("telemetry_messages.py"),
            "manifest": str(path)}


class Bridge:
    def __init__(self, run: Path):
        self.run = run
        self.out = run / "telemetry"
        self.out.mkdir(parents=True, exist_ok=True)
        self.finalize = run / "control/finalize"
        self.tf = TfCache()
        self.collector = None
        self.started = wall()
        self.seq = 0
        self.layer_seq = defaultdict(int)
        self.last_seq = {}
        self.last_write = defaultdict(float)
        self.event_times = defaultdict(lambda: deque(maxlen=400))
        self.dropped_run_bound = 0
        self.skips = defaultdict(int)
        self.plan_prev = None
        self.plan_seq = 0
        self.plan_payload = None
        self.plan_events = deque(maxlen=10)
        self.mppi_seq = 0
        self.mppi_payload = None
        self.scan_summary = None
        self.scan_payload = None
        self.costmap_payload = {"local": None, "global": None}
        self.costmap_seq = {"local": 0, "global": 0}
        self.costmap_channel = {"local": None, "global": None}
        self.map_payload = None
        self.map_cells = None
        self.map_version = None
        self.map_update_seq = 0
        self.map_changed = 0
        self.map_changed_bbox = None
        self.map_mode = "UNKNOWN"
        self.map_publishers = []
        self.status = {"navigation": None, "slam": None, "safety": None}
        self.status_age = {}
        self.lifecycle = deque(maxlen=12)
        self.lifecycle_seen = set()
        self.health = None
        self.config = {}

    # ------------------------------------------------------------- files ----
    def atomic(self, name, payload):
        path = self.out / name
        temp = path.with_name("." + path.name + ".tmp")
        try:
            temp.write_text(json.dumps(payload, ensure_ascii=False, allow_nan=False),
                            encoding="utf-8")
            os.replace(temp, path)
        except (OSError, ValueError):
            try:
                temp.unlink()
            except OSError:
                pass

    def write_layer(self, name, payload):
        self.layer_seq[name] += 1
        payload = dict(payload)
        payload.setdefault("layer_sequence", self.layer_seq[name])
        self.atomic(f"{name}.json", payload)

    def stub(self, name, layer, reason):
        self.write_layer(name, {
            "schema": LAYER, "layer": layer, "run_id": self.run.name,
            "source": "LIVE", "state": "NOT_AVAILABLE", "reason": reason,
            "receive_time": wall(), "data_age_ms": None,
        })

    def write_stubs(self):
        for name, layer in (("scan", "scan"), ("plan", "global_plan"),
                            ("mppi", "mppi_optimal"),
                            ("costmap_local", "local_costmap"),
                            ("costmap_global", "global_costmap"),
                            ("map", "map")):
            self.stub(name, layer, "awaiting_sample")

    # ------------------------------------------------------------ events ----
    def observe(self, event, count_rate=True):
        if event.get("run_id") != self.run.name:
            self.dropped_run_bound += 1
            return
        topic = event.get("topic") or ""
        now = time.monotonic()
        if count_rate:
            self.event_times[topic].append(now)
            if topic.endswith("_raw"):
                self.event_times[topic[:-4]].append(now)
        if topic in ("/tf", "/tf_static"):
            self.tf.add_event(event, static=topic == "/tf_static")
        key = event.get("kind")
        payload = event.get("payload") or {}
        if key == "navigation_status":
            self.status["navigation"] = {"goals": payload.get("goals") or [],
                                         "topic": topic, "received": event.get("received_timestamp")}
            self.status_age["navigation"] = event.get("received_timestamp")
        elif key == "slam_status":
            self.status["slam"] = {"transition": payload.get("transition"),
                                   "start_state": payload.get("start_state"),
                                   "goal_state": payload.get("goal_state"),
                                   "topic": topic, "received": event.get("received_timestamp")}
            self.status_age["slam"] = event.get("received_timestamp")
        elif key == "safety_status":
            self.status["safety"] = {"action_type": payload.get("action_type"),
                                     "polygon_name": payload.get("polygon_name"),
                                     "topic": topic, "received": event.get("received_timestamp")}
            self.status_age["safety"] = event.get("received_timestamp")
        elif key in ("navigation_lifecycle", "safety_lifecycle"):
            transition = payload.get("transition") or {}
            node = topic.split("/")[1] if topic.count("/") >= 2 else topic
            event_name = transition.get("label") or transition.get("id")
            stamp_sim = (event.get("stamp_ns") or 0) / 1e9
            identity = (node, event_name, stamp_sim)
            # Snapshot events are re-observed every poll; keep one row each.
            if identity not in self.lifecycle_seen:
                if len(self.lifecycle_seen) > 64:
                    self.lifecycle_seen.clear()
                self.lifecycle_seen.add(identity)
                self.lifecycle.append({"node": node, "event": event_name,
                                       "stamp_sim": stamp_sim})

    def age_ms(self, channel):
        row = (self.health or {}).get("channels", {}).get(channel) or {}
        age = row.get("age_s")
        return None if age is None else int(max(0.0, age) * 1000)

    def channel_status(self, channel):
        return ((self.health or {}).get("channels", {}).get(channel) or {}).get("status")

    # ------------------------------------------------------------- layers ----
    def maybe_scan(self, event):
        if not event or event.get("sequence") == self.last_seq.get("scan"):
            return
        if time.monotonic() - self.last_write["scan"] < SCAN_WRITE_GUARD:
            return
        payload = event.get("payload") or {}
        ranges = payload.get("ranges") or []
        angle_min = payload.get("angle_min")
        increment = payload.get("angle_increment")
        range_min = payload.get("range_min")
        range_max = payload.get("range_max")
        if angle_min is None or increment is None or range_min is None or range_max is None:
            return
        frame = event.get("frame_id") or "base_scan"
        stamp = int(event.get("stamp_ns") or 0)
        anchor = self.tf.lookup("map", frame, stamp, TF_TOL_NS)
        if anchor is None:
            self.skips["scan_no_tf_at_stamp"] += 1
            return
        ox, oy, oyaw, tf_age = anchor
        xs, ys = [], []
        raw_count = len(ranges)
        for index in range(0, raw_count, 2):       # halve the beam count first
            value = ranges[index]
            if value is None:
                continue
            value = float(value)
            if not math.isfinite(value) or value < range_min or value >= range_max - 0.015:
                continue
            angle = angle_min + index * increment + oyaw
            xs.append(ox + value * math.cos(angle))
            ys.append(oy + value * math.sin(angle))
        if not xs:
            return
        step = max(1, len(xs) // 360)
        points = [[head_mm(x), head_mm(y)] for x, y in zip(xs[::step], ys[::step])]
        self.scan_payload = {
            "schema": LAYER, "layer": "scan", "run_id": self.run.name,
            "source": "LIVE", "frame_id": "map", "source_frame": frame,
            "sequence": event.get("sequence"), "stamp_sim": (stamp / 1e9) if stamp else None,
            "receive_time": iso_epoch(event.get("received_timestamp")),
            "data_age_ms": self.age_ms("scan"), "origin_mm": [head_mm(ox), head_mm(oy)],
            "origin_tf_age_ms": tf_age, "points": points, "points_n": len(points),
            "raw_points": raw_count, "angle_min": angle_min, "angle_max": payload.get("angle_max"),
            "angle_increment": increment, "range_min_m": range_min, "range_max_m": range_max,
            "source_topic": "/scan", "note": "polar ranges transformed by TF map<-base_scan "
                                             "at the scan stamp; not plotted as local angles",
        }
        self.scan_summary = {"frame_id": frame, "points_n": len(points),
                             "age_ms": self.age_ms("scan"), "stamp_sim": self.scan_payload["stamp_sim"],
                             "origin_tf_age_ms": tf_age}
        self.last_seq["scan"] = event.get("sequence")
        self.last_write["scan"] = time.monotonic()
        self.write_layer("scan", self.scan_payload)

    def transform_path(self, event, cap):
        payload = event.get("payload") or {}
        poses = payload.get("poses") or []
        if not poses:
            return None
        frame = event.get("frame_id") or "map"
        stamp = int(event.get("stamp_ns") or 0)
        if frame != "map" and stamp <= 0:
            self.skips["path_without_stamp"] += 1
            return None
        anchor = (0.0, 0.0, 0.0, 0) if frame == "map" else self.tf.lookup(
            "map", frame, stamp, TF_TOL_FAST_NS)
        if anchor is None:
            self.skips[f"path_no_tf:{frame}"] += 1
            return None
        ax, ay, ayaw, tf_age = anchor
        c, s = math.cos(ayaw), math.sin(ayaw)
        step = max(1, len(poses) // cap) if len(poses) > cap else 1
        picked = poses[::step]
        if picked[-1] is not poses[-1]:
            picked = picked + [poses[-1]]
        points = []
        for row in picked:
            position = row.get("position") or {}
            x = float(position.get("x") or 0.0)
            y = float(position.get("y") or 0.0)
            yaw = quat_yaw(row.get("orientation") or {})
            tx, ty = ax + c * x - s * y, ay + s * x + c * y
            points.append([head_mm(tx), head_mm(ty),
                           int(round(math.degrees(clamp_angle(yaw + ayaw)) * 1000)),
                           int(row.get("stamp_ns") or 0)])
        return {"points": points, "frame_original": frame,
                "transformed": frame != "map",
                "tf_age_ms": tf_age, "stamp_ns": stamp,
                "frame_stamp_ns": int(picked[-1].get("stamp_ns") or 0)}

    def maybe_plan(self, event):
        if not event or event.get("sequence") == self.last_seq.get("plan"):
            return
        result = self.transform_path(event, 260)
        if result is None:
            return
        points = result["points"]
        length = 0.0
        for a, b in zip(points, points[1:]):
            length += math.hypot(b[0] - a[0], b[1] - a[1]) / 1000.0
        start, goal = points[0], points[-1]
        changed = (self.plan_payload is None
                   or self.plan_payload.get("points_n") != len(points)
                   or math.dist(self.plan_payload["start_mm"], start[:2]) > 30
                   or math.dist(self.plan_payload["goal_mm"], goal[:2]) > 30
                   or abs((self.plan_payload.get("length_m") or 0.0) - length) > 0.10)
        self.plan_seq += 1
        self.plan_payload = {
            "schema": LAYER, "layer": "global_plan", "run_id": self.run.name,
            "source": "LIVE", "frame_id": "map", "source_topic": PLAN_TOPIC,
            "sequence": self.plan_seq, "event_sequence": event.get("sequence"),
            "stamp_sim": (result["stamp_ns"] / 1e9) if result["stamp_ns"] else None,
            "receive_time": iso_epoch(event.get("received_timestamp")),
            "data_age_ms": self.age_ms("global_path"), "changed": bool(changed),
            "events": list(self.plan_events)[-8:], "points_n": len(points),
            "length_m": round(length, 3), "start_mm": [start[0], start[1]],
            "goal_mm": [goal[0], goal[1]], "goal_yaw_urad": int(goal[2] * 1000),
            "frame_original": result["frame_original"], "transformed": result["transformed"],
            "tf_age_ms": result["tf_age_ms"], "points": [row[:3] for row in points],
        }
        if changed:
            self.plan_events.append({"event": "plan_received", "sequence": self.plan_seq,
                                     "points_n": len(points), "length_m": round(length, 3),
                                     "stamp_sim": self.plan_payload["stamp_sim"]})
            self.plan_payload["events"] = list(self.plan_events)[-8:]
        self.plan_prev = points
        self.last_seq["plan"] = event.get("sequence")
        self.write_layer("plan", self.plan_payload)

    def maybe_mppi(self, event):
        if not event or event.get("sequence") == self.last_seq.get("mppi"):
            return
        if time.monotonic() - self.last_write["mppi"] < MPPI_WRITE_GUARD:
            return
        result = self.transform_path(event, 80)
        if result is None:
            return
        self.mppi_seq += 1
        self.mppi_payload = {
            "schema": LAYER, "layer": "mppi_optimal", "run_id": self.run.name,
            "source": "LIVE", "frame_id": "map", "source_topic": MPPI_TOPIC,
            "sequence": self.mppi_seq, "event_sequence": event.get("sequence"),
            "stamp_sim": (result["stamp_ns"] / 1e9) if result["stamp_ns"] else None,
            "receive_time": iso_epoch(event.get("received_timestamp")),
            "data_age_ms": self.age_ms("local_trajectory"),
            "points_n": len(result["points"]), "frame_original": result["frame_original"],
            "transformed": result["transformed"], "tf_age_ms": result["tf_age_ms"],
            "points": [row[:3] for row in result["points"]],
        }
        self.last_seq["mppi"] = event.get("sequence")
        self.last_write["mppi"] = time.monotonic()
        self.write_layer("mppi", self.mppi_payload)

    def maybe_costmap(self, event, name):
        if not event:
            return
        key = f"costmap_{name}"
        if event.get("sequence") == self.last_seq.get(key):
            return
        if time.monotonic() - self.last_write[key] < COSTMAP_WRITE_GUARD[name]:
            return
        payload = event.get("payload") or {}
        width = int(payload.get("width") or 0)
        height = int(payload.get("height") or 0)
        if width <= 0 or height <= 0 or not payload.get("data"):
            return
        try:
            raw = zlib.decompress(base64.b64decode(payload["data"]))
        except (ValueError, zlib.error):
            return
        if len(raw) != width * height:
            return
        import numpy as np

        if payload.get("cell_type") == "uint8":
            cells = np.frombuffer(raw, dtype=np.uint8).copy()
            source = "costmap_raw"
        else:
            occupancy = np.frombuffer(raw, dtype=np.int8)
            cells = np.where(occupancy < 0, 255,
                             np.where(occupancy >= 100, 254,
                                      np.clip(occupancy.astype(np.int32) * 254 // 100,
                                              1, 252))).astype(np.uint8)
            source = "occupancy_fallback"
        frame = event.get("frame_id") or "map"
        stamp = int(payload.get("update_stamp_ns") or event.get("stamp_ns") or 0)
        if frame != "map" and stamp <= 0:
            self.skips[f"costmap_without_stamp:{name}"] += 1
            return
        anchor = (0.0, 0.0, 0.0, 0) if frame == "map" else self.tf.lookup(
            "map", frame, stamp, TF_TOL_FAST_NS)
        if frame != "map" and anchor is None:
            self.skips[f"costmap_no_tf:{name}"] += 1
            return
        origin = payload.get("origin") or {}
        position = origin.get("position") or {}
        origin_yaw = float(payload.get("origin_yaw") or 0.0)
        channel = f"{name}_costmap_raw" if source == "costmap_raw" else f"{name}_costmap"
        doc = {
            "schema": LAYER, "layer": f"{name}_costmap", "run_id": self.run.name,
            "source": "LIVE", "frame_id": frame, "sequence": event.get("sequence"),
            "stamp_sim": (stamp / 1e9) if stamp else None,
            "receive_time": iso_epoch(event.get("received_timestamp")),
            "data_age_ms": self.age_ms(channel),
            "width": width, "height": height,
            "resolution_m": float(payload.get("resolution") or 0.0),
            "origin": [float(position.get("x") or 0.0),
                       float(position.get("y") or 0.0), origin_yaw],
            "frame_pose": ({"x_mm": head_mm(anchor[0]), "y_mm": head_mm(anchor[1]),
                            "yaw_urad": head_urad(anchor[2]), "age_ms": anchor[3]}
                           if anchor is not None else None),
            "frame_transformed": bool(anchor is not None),
            "encoding": ("uint8-cost: 0 free, 1..252 inflated, 253 inscribed, "
                         "254 lethal, 255 unknown" if source == "costmap_raw"
                         else "int8 occupancy -> cost fallback (raw stream unavailable)"),
            "cells_b64": base64.b64encode(cells.tobytes()).decode("ascii"),
            "hash": hashlib.sha256(cells.tobytes()).hexdigest()[:16],
            "source_topic": f"/{name}_costmap/costmap_raw" if source == "costmap_raw"
                            else f"/{name}_costmap/costmap",
            "source_kind": source,
        }
        self.costmap_payload[name] = doc
        self.costmap_seq[name] = event.get("sequence")
        self.costmap_channel[name] = channel
        self.last_seq[key] = event.get("sequence")
        self.last_write[key] = time.monotonic()
        self.write_layer(key, doc)

    def map_mode_for(self, publishers):
        publishers = sorted(set(publishers or []))
        if len(publishers) != 1:
            # Two publishers would make the label a guess; say UNKNOWN and
            # keep the actual publisher list visible in the UI.
            return "UNKNOWN"
        only = publishers[0]
        if "slam_toolbox" in only:
            return "SLAM_ONLINE"
        if "map_server" in only:
            return "STATIC_MAP"
        return "UNKNOWN"

    def maybe_map(self, event):
        publishers = ((self.health or {}).get("channels", {}).get("map") or {}).get("publishers") or []
        mode = self.map_mode_for(publishers)
        mode_changed = mode != self.map_mode or list(publishers) != self.map_publishers
        if event is None:
            if mode_changed and self.map_payload is not None:
                self.map_mode, self.map_publishers = mode, list(publishers)
                self.map_payload.update({"mode": mode, "publishers": list(publishers)})
                self.write_layer("map", self.map_payload)
            return
        if event.get("sequence") == self.last_seq.get("map") and not mode_changed:
            return
        payload = event.get("payload") or {}
        width = int(payload.get("width") or 0)
        height = int(payload.get("height") or 0)
        if width <= 0 or height <= 0 or not payload.get("data"):
            return
        try:
            raw = zlib.decompress(base64.b64decode(payload["data"]))
        except (ValueError, zlib.error):
            return
        if len(raw) != width * height:
            return
        import numpy as np

        cells = np.frombuffer(raw, dtype=np.int8).copy()
        digest = hashlib.sha256(cells.tobytes()).hexdigest()
        version = "sha256:" + digest[:16]
        changed_count = 0
        bbox = None
        if self.map_cells is not None and self.map_cells.shape == cells.shape:
            diff = cells != self.map_cells
            changed_count = int(diff.sum())
            if changed_count:
                ys, xs = np.nonzero(diff)
                bbox = [int(xs.min()), int(ys.min()),
                        int(xs.max()) - int(xs.min()) + 1,
                        int(ys.max()) - int(ys.min()) + 1]
        version_changed = version != self.map_version
        if not version_changed and not mode_changed:
            self.map_cells = cells
            return
        self.map_cells = cells
        self.map_version = version
        self.map_update_seq += 1
        self.map_changed = changed_count
        self.map_changed_bbox = bbox
        self.map_mode, self.map_publishers = mode, list(publishers)
        origin = payload.get("origin") or {}
        position = origin.get("position") or {}
        native = cells.view(np.uint8)      # -1 becomes 255 for the page
        stamp = int(event.get("stamp_ns") or payload.get("map_load_stamp_ns") or 0)
        self.map_payload = {
            "schema": LAYER, "layer": "map", "run_id": self.run.name, "source": "LIVE",
            "frame_id": event.get("frame_id") or "map",
            "sequence": self.map_update_seq, "stamp_sim": (stamp / 1e9) if stamp else None,
            "receive_time": iso_epoch(event.get("received_timestamp")),
            "data_age_ms": self.age_ms("map"), "mode": mode, "publishers": list(publishers),
            "version": version, "changed_count": changed_count,
            "changed_bbox_xywh": bbox, "width": width, "height": height,
            "resolution_m": float(payload.get("resolution") or 0.0),
            "origin": [float(position.get("x") or 0.0),
                       float(position.get("y") or 0.0),
                       float(payload.get("origin_yaw") or 0.0)],
            "encoding": "int8 occupancy; unknown -1 encoded as 255 for the canvas",
            "cells_b64": base64.b64encode(native.tobytes()).decode("ascii"),
        }
        self.last_seq["map"] = event.get("sequence")
        self.write_layer("map", self.map_payload)

    # ------------------------------------------------------------- latest ----
    def pose_payload(self, events):
        event = events.get("pose")
        if not event:
            return None
        payload = event.get("payload") or {}
        position = payload.get("position") or {}
        yaw = float(payload.get("yaw") or 0.0)
        status = self.channel_status("pose")
        return {
            "frame_id": "map", "source": "TF map->base_link",
            "child_frame_id": payload.get("child_frame_id") or "base_link",
            "x_mm": head_mm(position.get("x") or 0.0),
            "y_mm": head_mm(position.get("y") or 0.0),
            "yaw_urad": head_urad(yaw), "yaw_rad": yaw,
            "stamp_sim": (int(event.get("stamp_ns") or 0) / 1e9) if event.get("stamp_ns") else None,
            "odom_stamp_ns": payload.get("odom_stamp_ns"),
            "age_ms": self.age_ms("pose"), "status": status,
        }

    def latest_document(self, events):
        health = self.health or {}
        channels = health.get("channels") or {}
        pose = self.pose_payload(events)
        odom_event = events.get("odom")
        odom = None
        if odom_event:
            twist = (odom_event.get("payload") or {}).get("twist") or {}
            linear = twist.get("linear") or {}
            angular = twist.get("angular") or {}
            odom = {"linear": float(linear.get("x") or 0.0),
                    "angular": float(angular.get("z") or 0.0),
                    "frame_id": odom_event.get("frame_id"),
                    "age_ms": self.age_ms("odom")}
        cmd_event = events.get("cmd_vel")
        cmd = None
        if cmd_event:
            linear = (cmd_event.get("payload") or {}).get("linear") or {}
            angular = (cmd_event.get("payload") or {}).get("angular") or {}
            cmd = {"linear": float(linear.get("x") or 0.0),
                   "angular": float(angular.get("z") or 0.0),
                   "age_ms": self.age_ms("cmd_vel")}
        plan = None
        if self.plan_payload:
            plan = {"points_n": self.plan_payload["points_n"],
                    "length_m": self.plan_payload["length_m"],
                    "goal_mm": self.plan_payload["goal_mm"],
                    "sequence": self.plan_payload["sequence"],
                    "stamp_sim": self.plan_payload["stamp_sim"],
                    "age_ms": self.age_ms("global_path")}
        mppi = None
        if self.mppi_payload:
            mppi = {"points_n": self.mppi_payload["points_n"],
                    "sequence": self.mppi_payload["sequence"],
                    "stamp_sim": self.mppi_payload["stamp_sim"],
                    "age_ms": self.age_ms("local_trajectory")}
        local = self.costmap_payload["local"]
        glob = self.costmap_payload["global"]
        map_row = self.map_payload
        self.seq += 1
        sim_now = None
        for candidate in (pose, self.scan_payload, self.plan_payload, self.mppi_payload):
            if candidate and candidate.get("stamp_sim"):
                sim_now = max(sim_now or 0.0, float(candidate["stamp_sim"]))
        return {
            "schema": SCHEMA, "run_id": self.run.name, "source": "LIVE",
            "produced_at": wall(), "started_at": self.started,
            "sequence": self.seq, "sim_now_s": sim_now,
            "collector": {"state": health.get("state"), "node": health.get("node_name"),
                          "domain_id": health.get("domain_id"),
                          "dropped": health.get("dropped"),
                          "event_depth": health.get("event_depth")},
            "map_mode": self.map_mode, "map_publisher": self.map_publishers,
            "pose": pose, "odom_twist": odom, "cmd_vel": cmd,
            "scan": self.scan_summary,
            "global_plan": plan, "mppi": mppi,
            "local_costmap": ({"width": local["width"], "height": local["height"],
                               "resolution_m": local["resolution_m"],
                               "frame_id": local["frame_id"],
                               "source": local["source_kind"],
                               "age_ms": self.age_ms(self.costmap_channel["local"] or
                                                     "local_costmap")}
                              if local else None),
            "global_costmap": ({"width": glob["width"], "height": glob["height"],
                                "resolution_m": glob["resolution_m"],
                                "frame_id": glob["frame_id"],
                                "source": glob["source_kind"],
                                "age_ms": self.age_ms(self.costmap_channel["global"] or
                                                      "global_costmap")}
                               if glob else None),
            "map": ({"version": self.map_version, "width": map_row["width"],
                     "height": map_row["height"], "resolution_m": map_row["resolution_m"],
                     "origin": map_row["origin"], "mode": self.map_mode,
                     "age_ms": self.age_ms("map"),
                     "update_sequence": self.map_update_seq} if map_row else None),
            "amcl_pose": None,
            "tf": self.tf.table(),
            "config": self.config,
            "counts": {"scan": self.layer_seq["scan"], "plan": self.plan_seq,
                       "mppi": self.mppi_seq, "map_updates": self.map_update_seq},
            "channels": {key: {"status": row.get("status"), "reason": row.get("reason"),
                               "age_s": row.get("age_s"), "publishers": row.get("publishers")}
                         for key, row in channels.items()},
        }

    def rate_table(self):
        now = time.monotonic()
        out = {}
        for topic, rows in self.event_times.items():
            recent = [row for row in rows if now - row <= 3.0]
            out[topic] = {"count_3s": len(recent), "hz": round(len(recent) / 3.0, 2),
                          "age_ms": int((now - rows[-1]) * 1000) if rows else None}
        return out

    def diagnostics_document(self):
        health = self.health or {}
        channels = health.get("channels") or {}
        publishers = sorted({name for row in channels.values()
                             for name in (row.get("publishers") or [])})
        try:
            load = [float(value) for value in Path("/proc/loadavg").read_text().split()[:3]]
            info = {}
            for line in Path("/proc/meminfo").read_text().splitlines():
                key, _, rest = line.partition(":")
                info[key] = rest.strip()
            total = int(info.get("MemTotal", "0 kB").split()[0])
            available = int(info.get("MemAvailable", "0 kB").split()[0])
            memory = {"total_mb": total // 1024, "available_mb": available // 1024,
                      "used_pct": round(100.0 * (total - available) / total, 1) if total else None}
        except OSError:
            load, memory = None, None
        navigation = self.status.get("navigation")
        navigation_age = None
        if navigation and navigation.get("received"):
            stamp = iso_epoch(navigation["received"])
            navigation_age = int(max(0.0, wall() - stamp) * 1000) if stamp else None
        safety = self.status.get("safety")
        safety_age = None
        if safety and safety.get("received"):
            stamp = iso_epoch(safety["received"])
            safety_age = int(max(0.0, wall() - stamp) * 1000) if stamp else None
        slam = self.status.get("slam")
        slam_age = None
        if slam and slam.get("received"):
            stamp = iso_epoch(slam["received"])
            slam_age = int(max(0.0, wall() - stamp) * 1000) if stamp else None
        self.layer_seq["diagnostics"] += 1
        return {
            "schema": LAYER, "layer": "diagnostics", "run_id": self.run.name,
            "source": "LIVE", "frame_id": "map",
            "sequence": self.layer_seq["diagnostics"], "stamp_sim": None,
            "receive_time": wall(), "data_age_ms": 0,
            "collector": {"state": health.get("state"), "node": health.get("node_name"),
                          "domain_id": health.get("domain_id"),
                          "event_depth": health.get("event_depth"),
                          "event_capacity": health.get("event_capacity"),
                          "ingress_depth": health.get("ingress_depth"),
                          "dropped": health.get("dropped"),
                          "last_sequence": health.get("last_sequence")},
            "nodes": publishers, "node_count": len(publishers),
            "topics": self.rate_table(), "tf": self.tf.table(),
            "tf_age_ms": self.age_ms("tf"),
            "amcl_pose": None,
            "navigation": navigation, "navigation_age_ms": navigation_age,
            "safety": safety, "safety_age_ms": safety_age,
            "slam": slam, "slam_age_ms": slam_age,
            "bt_events": list(self.lifecycle)[-6:],
            "bt_age_ms": navigation_age,
            "map_mode": self.map_mode, "map_publisher": self.map_publishers,
            "map_updates": {"sequence": self.map_update_seq, "version": self.map_version,
                            "changed_count": self.map_changed,
                            "last_receive_age_ms": self.age_ms("map")},
            "system": {"loadavg": load, "memory": memory,
                       "source": "/proc (isolated ROS namespace view)"},
            "config": self.config,
            "skips": dict(self.skips),
            "channels": {key: {"status": row.get("status"), "reason": row.get("reason"),
                               "topic": row.get("topic"), "age_s": row.get("age_s"),
                               "publishers": row.get("publishers"),
                               "last_sequence": row.get("last_sequence")}
                         for key, row in channels.items()},
        }

    # --------------------------------------------------------------- loop ----
    def poll(self):
        drained = self.collector.drain_events(128) if self.collector else []
        for event in drained:
            self.observe(event)
        snapshot = self.collector.latest_snapshot()
        if snapshot.get("run_id") != self.run.name:
            return
        self.health = snapshot.get("health") or {}
        events = snapshot.get("events") or {}
        for key, event in events.items():
            if key in ("tf", "tf_static"):
                self.tf.add_event(event, static=key == "tf_static")
            else:
                self.observe(event, count_rate=False)
        self.maybe_scan(events.get("scan"))
        self.maybe_plan(events.get("global_path"))
        self.maybe_mppi(events.get("local_trajectory"))
        for name in ("local", "global"):
            raw_key = f"{name}_costmap_raw"
            standard_key = f"{name}_costmap"
            # Prefer the lossless raw Costmap only while that stream is OK;
            # otherwise the standard OccupancyGrid is the fresher real source.
            source = raw_key if self.channel_status(raw_key) == "OK" else standard_key
            self.maybe_costmap(events.get(source), name)
        self.maybe_map(events.get("map"))
        self.atomic("latest.json", self.latest_document(events))
        if wall() - self.last_write["diagnostics"] >= 1.0:
            self.last_write["diagnostics"] = wall()
            self.write_layer("diagnostics", self.diagnostics_document())
        self.config = {"mppi_candidates": False,
                       "collector": "codex TelemetryCollector",
                       "candidates": "NOT_AVAILABLE: /trajectories MarkerArray is not a bound "
                                     "Codex stream; optimal trajectory is the real MPPI output"}

    def run_loop(self):
        while not self.finalize.is_file():
            try:
                self.poll()
            except Exception as error:            # never kill the stack; log and retry
                self.atomic("bridge_error.json", {
                    "schema": LAYER, "run_id": self.run.name, "source": "LIVE",
                    "error": f"{type(error).__name__}: {error}", "at": wall()})
            time.sleep(0.2)


def main(run_dir):
    run = Path(run_dir).resolve()
    out = run / "telemetry"
    out.mkdir(parents=True, exist_ok=True)
    manifest = verify_codex_manifest()
    if not manifest["ok"]:
        (out / "bridge_error.json").write_text(
            json.dumps({"schema": LAYER, "run_id": run.name, "source": "LIVE",
                        "error": "Codex telemetry manifest mismatch",
                        "manifest": manifest}, ensure_ascii=False) + "\n", encoding="utf-8")
        print(f"manifest failure: {manifest}", file=sys.stderr, flush=True)
        return 1
    TelemetryCollector = load_collector()
    collector = TelemetryCollector(domain_id=int(os.environ.get("ROS_DOMAIN_ID", "198")))
    bridge = Bridge(run)
    bridge.collector = collector
    bridge.write_stubs()
    collector.start(run.name)
    bridge.atomic("bridge.json", {
        "schema": "w26715.c6.bridge.1", "run_id": run.name,
        "collector": str(CODEX_RELATIVE.as_posix() + "/telemetry_collector.py"),
        "manifest": manifest, "domain_id": collector.health().get("domain_id"),
        "read_only": "collector exposes no publisher, service or action client",
        "started_at": wall(),
    })
    try:
        bridge.run_loop()
    finally:
        collector.close()
    return 0


if __name__ == "__main__":
    signal.signal(signal.SIGTERM, lambda *_: sys.exit(0))
    raise SystemExit(main(sys.argv[1]))

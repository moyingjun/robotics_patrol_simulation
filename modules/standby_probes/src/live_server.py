#!/usr/bin/env python3
"""W2.67-15-S2-C1 read-only live adapter.

Bridges one isolated Phase A zero-target standby run (Gazebo + Nav2 + observer +
Motion Arbiter + R3 stop worker + operator service) to the frozen S2 HTTP
surface:

    GET  /api/s2/context
    GET  /api/s2/status
    GET  /api/s2/health        (diagnostic extension, read-only)

Every POST (and PUT/PATCH/DELETE) is rejected with 405.  This process only
reads run files and the operator Unix socket with {"op": "state"}; it never
starts ROS, never calls Nav2, and never publishes /cmd_vel.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import math
import os
import re
import signal
import socket
import sys
import threading
import time
from datetime import datetime, timezone
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import urlsplit

HERE = Path(__file__).resolve().parent
CAND = HERE.parent
ARTIFACTS = CAND.parent
PROJECT = ARTIFACTS.parent

PHASE1 = ARTIFACTS / "simulation_standby"
SCENE_FILE = ARTIFACTS / "inventory_mapping/config/scene_resolved.json"
SKU_FILE = ARTIFACTS / "inventory_mapping/design/sku_catalog.yaml"
WEB = CAND / "web"

# W2.57 SCN-A SLAM map identity (also the S2 offline fixture map).  It is a
# reference constant, not data served to the page: the live digest is always
# recomputed from the live /map snapshot.
REFERENCE_DIGEST = "sha256:a260b3827beefb8313dd034edd611283849c31ecce062c2ef2f83a13bfdd807d"

SCHEMA_CONTEXT = "w26715.s2.ui.context.1"
SCHEMA_STATUS = "w26715.s2.ui.status.1"
SNAPSHOT_MAX_AGE_S = 3.0

STATE_LABEL = {"STANDBY": "待命", "STOP_LATCHED": "安全停止已锁存"}


def utc_now() -> str:
    return datetime.now(timezone.utc).isoformat(timespec="milliseconds")


def read_json(path: Path):
    return json.loads(path.read_text(encoding="utf-8"))


def read_json_safe(path: Path, default=None):
    try:
        return read_json(path)
    except (OSError, ValueError):
        return default


def load_sku_catalog() -> dict:
    """Read sku_id -> display_name from the W2.57 design catalog (PyYAML)."""
    import yaml

    document = yaml.safe_load(SKU_FILE.read_text(encoding="utf-8"))
    return {
        str(item["sku_id"]): str(item.get("display_name") or item["sku_id"])
        for item in document.get("skus", [])
        if isinstance(item, dict) and item.get("sku_id")
    }


def load_scene() -> dict:
    return read_json(SCENE_FILE)


def occupancy_digest(map_document: dict) -> str:
    cells = map_document.get("cells")
    if not isinstance(cells, list) or not cells:
        raise ValueError("live map has no occupancy cells")
    if any(value not in (-1, 0, 100) for value in cells):
        raise ValueError("live map occupancy is outside {-1, 0, 100}")
    origin = map_document["origin"]
    header = (
        "w266-occupancy-v1"
        f"|frame_id={map_document['frame']}"
        f"|width={int(map_document['width'])}"
        f"|height={int(map_document['height'])}"
        f"|resolution={float(map_document['resolution']):.9f}"
        f"|origin_x={float(origin[0]):.9f}"
        f"|origin_y={float(origin[1]):.9f}"
        f"|origin_yaw={float(origin[2]):.9f}"
        f"|count={len(cells)}"
    )
    payload = bytes(value & 0xFF for value in cells)
    return "sha256:" + hashlib.sha256(header.encode("utf-8") + b"\n" + payload).hexdigest()


def mm(value) -> int:
    return int(round(float(value) * 1000.0))


def urad(value) -> int:
    return int(round(float(value) * 1_000_000.0))


def rack_footprint(center_xy, yaw: float, width: float, depth: float) -> dict:
    """Axis-aligned bbox of a yawed rack rectangle (all W2.57 racks are ±90°)."""
    cx, cy = float(center_xy[0]), float(center_xy[1])
    cosine, sine = math.cos(yaw), math.sin(yaw)
    xs, ys = [], []
    for sx in (-0.5, 0.5):
        for sy in (-0.5, 0.5):
            lx, ly = sx * float(width), sy * float(depth)
            xs.append(cx + lx * cosine - ly * sine)
            ys.append(cy + lx * sine + ly * cosine)
    return {
        "x_min_mm": mm(min(xs)),
        "x_max_mm": mm(max(xs)),
        "y_min_mm": mm(min(ys)),
        "y_max_mm": mm(max(ys)),
    }


class LiveModel:
    def __init__(self, dest: Path, evidence: Path):
        self.dest = dest
        self.evidence = evidence
        self.lock = threading.Lock()
        self.context = None
        self.status = None
        self.health = None
        self.built_at = None
        self.built_mono = 0.0
        self.last_error = None
        self.run_dir = None
        self.samples_written = 0
        self.scene = load_scene()
        self.sku_names = load_sku_catalog()
        self.station_catalog = self._build_station_catalog()
        self.slot_scene = {slot["slot_id"]: slot for slot in self.scene["slots"]}
        self.slot_bin = {item["slot_id"]: item for item in self.scene["bins"]}
        self.slot_placard = {item["slot_id"]: item for item in self.scene["placards"]}
        self.started_at = utc_now()
        self.stop_event = threading.Event()
        self.prev_signature = None
        self.static_safety = {
            "read_only": True,
            "write_endpoints": [],
            "post_policy": "405 for every POST/PUT/PATCH/DELETE path",
            "motion_commands_enabled": False,
            "ros_commands_issued_by_adapter": [],
        }

    # ---------------------------------------------------------------- catalog
    def _build_station_catalog(self) -> list[dict]:
        datum = self.scene["map_offset"]
        rows = []
        for index, pose in enumerate(self.scene["observation_poses"]):
            label = chr(ord("A") + index)
            rack = pose["rack_id"]
            x_m = pose["pose_m"][0] + float(datum["x"])
            y_m = pose["pose_m"][1] + float(datum["y"])
            rows.append({
                "id": f"view:{pose['pose_id']}",
                "internal_id": pose["pose_id"],
                "label": label,
                "name": f"{rack} 货架观察站",
                "rack_id": rack,
                "display_order": index + 1,
                "pose": {"x_mm": mm(x_m), "y_mm": mm(y_m), "yaw_urad": urad(pose["yaw_rad"])},
                "slot_ids": list(pose["slots"]),
            })
        return rows

    def slot_station(self, slot_id: str) -> str:
        for station in self.station_catalog:
            if slot_id in station["slot_ids"]:
                return station["id"]
        return ""

    def slot_sku(self, slot_id: str) -> tuple[str, str, str | None]:
        bin_record = self.slot_bin.get(slot_id)
        if bin_record:
            sku_id = str(bin_record.get("sku_id") or "")
            return sku_id, self.sku_names.get(sku_id, "未登记 SKU"), bin_record.get("object_id")
        return "", "空位（无货箱）", None

    def slot_meta(self, slot_id: str) -> dict:
        record = self.slot_scene.get(slot_id, {})
        level = str(record.get("level") or slot_id.split("-")[1])
        column = str(record.get("column") or slot_id.split("-")[2])
        sku_id, sku_name, object_id = self.slot_sku(slot_id)
        placard = self.slot_placard.get(slot_id)
        return {
            "level": level,
            "column": column,
            "z_mm": mm(record.get("reference_pose_world_m", [0, 0, 0.64])[2]),
            "yaw_urad": urad(record.get("rack_yaw_rad", 0.0)),
            "display_offset_y_mm": -130 if level == "L1" else 130,
            "sku_id": sku_id,
            "sku_name": sku_name,
            "object_id": object_id,
            "marker_id": (self.slot_bin.get(slot_id) or {}).get("marker_id"),
            "placard_marker_id": (placard or {}).get("marker_id"),
        }

    # ------------------------------------------------------------------- run
    def resolve_run(self) -> Path | None:
        marker = self.dest / "live.path"
        if marker.is_file():
            try:
                target = Path(marker.read_text(encoding="utf-8").strip())
            except OSError:
                target = None
            if target and target.is_dir() and target.name == self.dest.name:
                return target
        if (self.dest / "map.json").is_file() and (self.dest / "run_meta.json").is_file():
            return self.dest
        return None

    def phase_a_status(self, run: Path) -> dict:
        sys.path.insert(0, str(PHASE1))
        try:
            from common import current_status  # noqa: WPS433 (pure Python, /proc + JSON)
        finally:
            if sys.path and sys.path[0] == str(PHASE1):
                sys.path.pop(0)
        try:
            return current_status(run)
        except Exception as exc:  # keep the adapter alive, report the failure
            return {"state": "WAITING_OR_OFFLINE", "ready": False, "error": f"{type(exc).__name__}: {exc}"}

    def arbiter_live_state(self, run: Path) -> dict:
        path = run / "operator.sock"
        if not path.exists():
            return {"ok": False, "error": "operator socket absent"}
        try:
            with socket.socket(socket.AF_UNIX) as connection:
                connection.settimeout(0.35)
                connection.connect(str(path))
                connection.sendall(json.dumps({"op": "state", "run_id": run.name}).encode() + b"\n")
                with connection.makefile("rb") as stream:
                    return json.loads(stream.readline(16384))
        except (OSError, ValueError) as exc:
            return {"ok": False, "error": f"{type(exc).__name__}: {exc}"}

    # --------------------------------------------------------------- context
    def build_context(self, run: Path, map_document: dict, digest: str) -> dict:
        datum = map_document.get("datum") or [2.6, 0.0, 0.0]
        racks = []
        rack_footprints = {}
        for rack in map_document["racks"]:
            footprint = rack_footprint(rack["map"], rack["yaw"], rack["width"], rack["depth"])
            rack_footprints[rack["id"]] = footprint
            racks.append({
                "rack_id": rack["id"],
                "label": rack["id"],
                "footprint": footprint,
                "center": {"x_mm": mm(rack["map"][0]), "y_mm": mm(rack["map"][1])},
                "levels": ["L1", "L2"],
                "columns": ["C1", "C2"],
            })
        slots = []
        for slot in map_document["slots"]:
            meta = self.slot_meta(slot["id"])
            station_id = self.slot_station(slot["id"])
            slots.append({
                "slot_id": slot["id"],
                "rack_id": slot["rack"],
                "level": meta["level"],
                "column": meta["column"],
                "station_id": station_id,
                "pose": {
                    "x_mm": mm(slot["map"][0]),
                    "y_mm": mm(slot["map"][1]),
                    "z_mm": meta["z_mm"],
                    "yaw_urad": meta["yaw_urad"],
                },
                "display_offset_y_mm": meta["display_offset_y_mm"],
                "sku_id": meta["sku_id"],
                "sku_name": meta["sku_name"],
                "rack_footprint": rack_footprints.get(slot["rack"]),
            })
        home = map_document.get("home") or {"x": 0.0, "y": 0.0, "yaw": 0.0}
        context = {
            "schema": SCHEMA_CONTEXT,
            "evidence_level": "LIVE",
            "run_id": run.name,
            "map_digest": digest,
            "map": {
                "frame_id": map_document["frame"],
                "map_digest": digest,
                "width": int(map_document["width"]),
                "height": int(map_document["height"]),
                "resolution_mm": mm(map_document["resolution"]),
                "origin_x_mm": mm(map_document["origin"][0]),
                "origin_y_mm": mm(map_document["origin"][1]),
                "occupancy": [int(value) for value in map_document["cells"]],
            },
            "home": {"x_mm": mm(home["x"]), "y_mm": mm(home["y"]), "yaw_urad": urad(home["yaw"])},
            # W2.57 SCN-A patrol region used as the UI's editable draft only.
            # C1 has no preview/plan endpoint, so this polygon is never submitted.
            "example_polygon": [
                {"x_mm": 450, "y_mm": -2150},
                {"x_mm": 4750, "y_mm": -2150},
                {"x_mm": 4750, "y_mm": 2150},
                {"x_mm": 450, "y_mm": 2150},
            ],
            "racks": racks,
            "slots": slots,
            "stations": [dict(row) for row in self.station_catalog],
            "ui": {
                "extensions": ["racks", "slots", "stations", "sku_name",
                               "display_offset_y_mm", "rack_footprint"],
                "note": ("racks/slots/stations are UI extensions over the frozen S2 context "
                         "contract; the contract top-level fields are run_id, map, map_digest, "
                         "home, example_polygon."),
                "slot_display_note": ("L1/L2 share the same map x/y; display_offset_y_mm "
                                      "separates them for a legible top-down view."),
                "source": "LIVE /map via Phase A operator service",
                "map_version": map_document.get("version"),
                "map_datum_m": datum,
                "read_only": True,
                "collector": "standby_probes/live_server",
            },
        }
        return context

    # ---------------------------------------------------------------- status
    def build_status(self, run: Path, map_document: dict, digest: str,
                     context: dict, phase_a: dict, arbiter_live: dict) -> dict:
        state = read_json(run / "state.json")
        pose = state.get("pose")
        if not isinstance(pose, dict):
            raise ValueError("live TF pose is not current")
        proof = read_json_safe(run / "proof.json", {}) or {}
        startup = read_json_safe(run / "startup-proof.json", {}) or {}
        meta = read_json_safe(run / "run_meta.json", {}) or {}
        inputs = read_json_safe(run / "inputs.json", {}) or {}
        stop_ready = read_json_safe(run / "control/stop_worker_ready.json", None)
        stop_state = read_json_safe(run / "control/stop_state.json", None)
        receipt = read_json_safe(run / "control/cancel_result.json", None)
        permit = read_json_safe(run / "route-permit.json", None)
        admission = read_json_safe(run / "control/admission.json", None)
        manager = read_json_safe(run / "manager/mission_state.json", None)
        summary = read_json_safe(run / "patrol/summary.json", None)

        arbiter = proof.get("arbiter") or {}
        checks = proof.get("checks") or {}
        violations = list(proof.get("violations") or [])
        action_violations = [item for item in violations if item.startswith("unexpected_action:")]
        arbitration_velocity = arbiter.get("velocity") or {"linear": 0.0, "angular": 0.0}
        cmd_velocity = state.get("velocity") or {}
        map_version = str(map_document.get("version") or "")
        computed_short = digest[7:23]
        version_short = map_version.split(":")[-1] if map_version else ""
        remaining = list((receipt or {}).get("remaining_active") or [])
        active_goals = len(remaining) if receipt else 0
        dispatch_count = int(state.get("dispatch_count") or 0)
        active_uuid = state.get("active_uuid")
        plan = state.get("plan")

        mapping_identity = {
            "live_digest": digest,
            "live_short": computed_short,
            "map_version": map_version,
            "version_short": version_short,
            "version_matches_digest": bool(version_short and version_short == computed_short),
            "matches_w257_reference": digest == REFERENCE_DIGEST,
            "reference_digest": REFERENCE_DIGEST,
            "width": int(map_document["width"]),
            "height": int(map_document["height"]),
            "resolution_m": float(map_document["resolution"]),
            "origin_m": [float(value) for value in map_document["origin"]],
            "frame_id": map_document["frame"],
        }
        planning_inputs = {
            key: {"path": str(value.get("path")), "sha256": value.get("sha256")}
            for key, value in inputs.items()
            if isinstance(value, dict) and value.get("sha256")
        }
        w260 = {
            "state": "NOT_STARTED",
            "checkpoint_present": manager is not None,
            "summary_present": summary is not None,
            "active_goal": False,
            "schema": (manager or {}).get("schema"),
            "phase": (manager or {}).get("phase"),
            "updated_at": (manager or {}).get("updated_at"),
            "stations_order": list((manager or {}).get("stations_order") or []),
            "completed": list((manager or {}).get("completed") or []),
            "failed": list((manager or {}).get("failed") or []),
            "note": ("Phase A standby stack does not start the W2.60 mission manager; "
                     "no mission checkpoint or patrol summary exists for this run."),
        }
        r3 = {
            "ready": stop_ready is not None,
            "ready_file": "control/stop_worker_ready.json" if stop_ready else None,
            "actions": list((stop_ready or {}).get("actions") or []),
            "ready_monotonic": (stop_ready or {}).get("monotonic"),
            "latched": stop_state is not None,
            "stop_state": (stop_state or {}).get("state"),
            "receipt_present": receipt is not None,
            "receipt_phase": (receipt or {}).get("phase"),
            "receipt_ok": (receipt or {}).get("ok"),
            "active_before": list((receipt or {}).get("active_before") or []),
            "remaining_active": remaining,
            "joint_window_s": (receipt or {}).get("joint_window_s"),
            "quiet": (receipt or {}).get("quiet"),
            "unverified_motion_risk": (receipt or {}).get("unverified_motion_risk"),
        }
        safety = {
            "active_navigation_goals": active_goals,
            "motion_lease": bool(arbiter.get("lease_handle_present")),
            "armed_action": bool(arbiter.get("armed_action")),
            "stationary": bool(checks.get("stationary")),
            "robots_velocity": {
                "linear_mps": float(arbitration_velocity.get("linear") or 0.0),
                "angular_radps": float(arbitration_velocity.get("angular") or 0.0),
            },
            "cmd_vel_latest": {
                "linear_mps": float(cmd_velocity.get("linear") or 0.0),
                "angular_radps": float(cmd_velocity.get("angular") or 0.0),
                "age_monotonic_s": None,
            },
            "dispatch_count": dispatch_count,
            "active_uuid": active_uuid,
            "plan_present": plan is not None,
            "admission_present": admission is not None,
            "action_violations": action_violations,
            "all_violations": violations,
            "gt_max_displacement_m": proof.get("gt_max_displacement_m"),
            "gt_max_yaw_rad": proof.get("gt_max_yaw_rad"),
            "evidence": [
                "Phase A observer proof violations == [] (it flags "
                "compute_path_to_pose/follow_path/navigate_to_pose submissions)",
                "Motion Arbiter lease_handle_present == false and armed_action == false",
                "observer checks.stationary == true; arbiter velocity is zero",
                "operator dispatch_count == 0, active_uuid == null, no plan, no admission record",
                ("R3 cancel receipt active_before = " + repr(r3["active_before"])) if receipt
                else "no control/admission.json in this run (no motion goal was ever admitted)",
            ],
        }
        if cmd_velocity.get("monotonic") and state.get("sample_at"):
            safety["cmd_vel_latest"]["age_monotonic_s"] = round(
                float(state["sample_at"]) - float(cmd_velocity["monotonic"]), 4)

        preflight = {
            "schema": "w26715.s2.c1.preflight.1",
            "source": "LIVE",
            "run_id": run.name,
            "phase_a": {
                "state": phase_a.get("state"),
                "ready": bool(phase_a.get("ready")),
                "operable": bool(phase_a.get("operable")),
                "movement_authorized": bool(phase_a.get("movement_authorized")),
                "reasons": list(phase_a.get("reasons") or []),
                "violations": list(phase_a.get("violations") or []),
                "ages": phase_a.get("ages") or {},
                "counts": phase_a.get("counts") or {},
                "lifecycle": phase_a.get("lifecycle") or {},
                "checks": phase_a.get("checks") or {},
                "map": phase_a.get("map") or {},
                "pose": phase_a.get("pose") or {},
                "gt_max_displacement_m": phase_a.get("gt_max_displacement_m"),
                "gt_max_yaw_rad": phase_a.get("gt_max_yaw_rad"),
                "identity": {
                    "run_id": meta.get("run_id"),
                    "boot_id": meta.get("boot_id"),
                    "net": meta.get("net"),
                    "observer_pid": meta.get("observer_pid"),
                    "observer_start": meta.get("observer_start"),
                    "profile": meta.get("profile"),
                    "ros_domain_id": meta.get("ros_domain_id"),
                    "gz_partition": meta.get("gz_partition"),
                    "supervisor_pid": meta.get("pid"),
                },
                "startup_proof": {
                    "ready": startup.get("ready"),
                    "state": startup.get("state"),
                    "reasons": startup.get("reasons"),
                    "violations": startup.get("violations"),
                    "movement_authorized": startup.get("movement_authorized"),
                    "monotonic": startup.get("monotonic"),
                },
                "permit": {
                    "present": permit is not None,
                    "uuid": (permit or {}).get("uuid"),
                    "valid": (permit or {}).get("valid"),
                    "generation": None,
                    "note": ("S2 permit_generation is issued at preview time; C1 forbids "
                             "preview, so no permit was generated in this standby run."),
                },
                "admission": {
                    "present": admission is not None,
                    "uuid": (admission or {}).get("uuid"),
                    "note": "control/admission.json is only written when a Nav2 goal is admitted.",
                },
            },
            "map_identity": mapping_identity,
            "planning_config": planning_inputs,
            "w260_manager": w260,
            "motion_arbiter": {
                "owner": arbiter.get("owner"),
                "mode": arbiter.get("mode"),
                "state": arbiter.get("state"),
                "ready": arbiter.get("ready"),
                "restful": arbiter.get("restful"),
                "gamepad_ready": arbiter.get("gamepad_ready"),
                "topology_verified": arbiter.get("topology_verified"),
                "lease_handle_present": arbiter.get("lease_handle_present"),
                "armed_action": arbiter.get("armed_action"),
                "velocity": arbitration_velocity,
                "snapshot": arbiter.get("snapshot"),
                "live_rpc": arbiter_live,
            },
            "r3_stop": r3,
            "safety": safety,
            "collector": {
                "snapshot_built_at": None,
                "read_only": True,
                "post_policy": "405",
                "static_safety": self.static_safety,
            },
        }
        return preflight, state, map_version, computed_short

    def compose_status(self, run: Path, context: dict, phase_a: dict,
                       arbiter_live: dict, map_document: dict, digest: str) -> dict:
        preflight, state, map_version, short = self.build_status(
            run, map_document, digest, context, phase_a, arbiter_live)
        pose = state["pose"]
        camera_stamp = state.get("camera_stamp")
        stamp = state.get("sample_at")
        camera = None
        if camera_stamp is not None:
            camera = {
                "url": f"/camera.jpg?t={int(round(float(camera_stamp) * 1000))}",
                "station_id": "",
                "label": "HOME 实时画面",
                "source": "Gazebo /inspection/camera/image via Phase A operator",
                "captured_sim": float(camera_stamp),
                "current": True,
            }
        stations = []
        for station in context["stations"]:
            stations.append({
                "id": station["id"],
                "label": station["label"],
                "name": station["name"],
                "order_index": station["display_order"],
                "state": "PENDING",
                "nav_status": "NOT_STARTED",
                "observation_status": "NOT_STARTED",
                "slots_total": len(station["slot_ids"]),
                "slots_observed": 0,
                "observation_window_s": 18.0,
                "arrival_sim_s": None,
                "slot_ids": list(station["slot_ids"]),
            })
        inventory_slots = []
        for slot in context["slots"]:
            meta = self.slot_meta(slot["slot_id"])
            inventory_slots.append({
                "slot_id": slot["slot_id"],
                "rack_id": slot["rack_id"],
                "level": slot["level"],
                "column": slot["column"],
                "station_id": slot["station_id"],
                "state": "UNKNOWN",
                "checked": False,
                "observing": False,
                "object_id": None,
                "sku_id": meta["sku_id"],
                "sku_name": meta["sku_name"],
                "marker_id": None,
                "placard_marker_id": meta["placard_marker_id"],
                "unknown_reason": None,
                "last_seen_sim": None,
                "last_decidable_sim": None,
                "last_observed_at": None,
                "anomaly_types": [],
                "evidence": None,
                "observed": False,
            })
        preflight["collector"]["snapshot_built_at"] = utc_now()
        preflight["collector"]["map_version"] = map_version
        preflight["collector"]["map_digest_short"] = short
        status = {
            "schema": SCHEMA_STATUS,
            "evidence_level": "LIVE",
            "run_id": run.name,
            "status": "IDLE",
            "phase": "IDLE",
            "binding": None,
            "execution_id": None,
            "current_station": None,
            "home": context["home"],
            "map_digest": digest,
            "stations": stations,
            "robot": {
                "pose": {
                    "x_mm": mm(pose["x"]),
                    "y_mm": mm(pose["y"]),
                    "yaw_urad": urad(pose["yaw"]),
                },
                "source": "TF map -> base_footprint (Phase A operator service)",
                "note": "零目标待命；未执行导航。",
                "velocity": preflight["safety"]["robots_velocity"],
            },
            "progress": {
                "stations_total": 4,
                "stations_done": 0,
                "stations_remaining": 4,
                "slots_total": 16,
                "slots_checked": 0,
                "slots_decided": 0,
                "percent": 0,
            },
            "inventory": {
                "scenario": "W2.57 SCN-A · 只读联调预检",
                "counts": {
                    "OCCUPIED": 0,
                    "EMPTY": 0,
                    "UNKNOWN": 0,
                    "CHECKED": 0,
                    "TOTAL": 16,
                },
                "observed": 0,
                "anomalies": [],
                "slots": inventory_slots,
                "frames_used": 0,
                "source": "未执行感知任务：C1 只读预检不启动巡检，16 个货位均为未观察/未判定。",
            },
            "perception": {
                "records": [],
                "frames_used": 0,
                "source": "未执行感知任务（C1 只读预检）",
            },
            "camera": camera,
            "anomalies": [],
            "evidence": None,
            "error": None,
            "stop": None,
            "pause": None,
            "checkpoint": None,
            "started_at": None,
            "finished_at": None,
            "updated_at": utc_now(),
            "preflight": preflight,
            "ui": {
                "source": "LIVE",
                "read_only": True,
                "note": "C1 只读联调预检：GET /api/s2/context|status；全部 POST 返回 405。",
                "run_dir": str(run),
                "sample_monotonic": stamp,
            },
            "mock": None,
        }
        return status

    # --------------------------------------------------------------- health
    def build_health(self, run: Path | None, snapshot_age: float, request_counts: dict) -> dict:
        with self.lock:
            context = self.context
            status = self.status
        preflight = (status or {}).get("preflight") or {}
        phase_a = preflight.get("phase_a") or {}
        arbiter = preflight.get("motion_arbiter") or {}
        r3 = preflight.get("r3_stop") or {}
        w260 = preflight.get("w260_manager") or {}
        safety = preflight.get("safety") or {}
        robot = (status or {}).get("robot") or {}
        ok = bool(
            context and status and snapshot_age < SNAPSHOT_MAX_AGE_S
            and phase_a.get("state") == "STANDBY" and phase_a.get("ready")
        )
        return {
            "ok": ok,
            "schema": "w26715.s2.c1.health.1",
            "source": "LIVE",
            "read_only": True,
            "write_endpoints": [],
            "post_policy": "405",
            "run_id": run.name if run else None,
            "run_dir": str(run) if run else None,
            "started_at": self.started_at,
            "updated_at": utc_now(),
            "snapshot_age_s": round(snapshot_age, 3),
            "snapshot_max_age_s": SNAPSHOT_MAX_AGE_S,
            "last_error": self.last_error,
            "phase_a_state": phase_a.get("state"),
            "phase_a_ready": phase_a.get("ready"),
            "map_digest": (context or {}).get("map_digest"),
            "map_version": (preflight.get("collector") or {}).get("map_version"),
            "map_size": [ (context or {}).get("map", {}).get("width"),
                          (context or {}).get("map", {}).get("height") ],
            "robot_pose_mm": robot.get("pose"),
            "motion_arbiter": {
                "state": arbiter.get("state"),
                "owner": arbiter.get("owner"),
                "restful": arbiter.get("restful"),
                "lease_handle_present": arbiter.get("lease_handle_present"),
                "armed_action": arbiter.get("armed_action"),
                "velocity": arbiter.get("velocity"),
            },
            "r3_stop": {
                "ready": r3.get("ready"),
                "actions": r3.get("actions"),
                "latched": r3.get("latched"),
                "receipt_present": r3.get("receipt_present"),
            },
            "w260_manager": {"state": w260.get("state"),
                             "checkpoint_present": w260.get("checkpoint_present")},
            "safety": {
                "active_navigation_goals": safety.get("active_navigation_goals"),
                "dispatch_count": safety.get("dispatch_count"),
                "gt_max_displacement_m": safety.get("gt_max_displacement_m"),
                "violations": safety.get("all_violations"),
            },
            "requests": dict(request_counts),
            "static_safety": self.static_safety,
        }

    # --------------------------------------------------------------- refresh
    def refresh(self) -> None:
        run = self.resolve_run()
        if run is None:
            self.last_error = "live.path / live run files are not available yet"
            return
        try:
            map_document = read_json(run / "map.json")
            digest = occupancy_digest(map_document)
            phase_a = self.phase_a_status(run)
            if phase_a.get("state") != "STANDBY" or not phase_a.get("ready"):
                raise ValueError(f"Phase A is not in STANDBY (state={phase_a.get('state')})")
            arbiter_live = self.arbiter_live_state(run)
            context = self.build_context(run, map_document, digest)
            status = self.compose_status(run, context, phase_a, arbiter_live, map_document, digest)
            now = time.monotonic()
            with self.lock:
                self.run_dir = run
                self.context = context
                self.status = status
                self.built_at = utc_now()
                self.built_mono = now
                self.last_error = None
            self.write_sample(status, run)
        except Exception as exc:
            self.last_error = f"{type(exc).__name__}: {exc}"

    def write_sample(self, status: dict, run: Path) -> None:
        """Append at most one compact evidence sample per second."""
        now = time.monotonic()
        if self.samples_written and now - getattr(self, "last_sample_mono", 0.0) < 1.0:
            return
        self.last_sample_mono = now
        self.samples_written += 1
        preflight = status["preflight"]
        arbiter = preflight["motion_arbiter"]
        r3 = preflight["r3_stop"]
        w260 = preflight["w260_manager"]
        safety = preflight["safety"]
        record = {
            "at": utc_now(),
            "run_id": run.name,
            "source": "LIVE",
            "phase_a_state": preflight["phase_a"]["state"],
            "phase_a_ready": preflight["phase_a"]["ready"],
            "proof_age_s": (preflight["phase_a"]["ages"] or {}).get("pose"),
            "lifecycle_active": (preflight["phase_a"]["checks"] or {}).get("lifecycle_active"),
            "map_digest": status["map_digest"],
            "map_version": preflight["collector"].get("map_version"),
            "robot_pose_mm": status["robot"]["pose"],
            "camera_stamp": (status.get("camera") or {}).get("captured_sim"),
            "arbiter_state": arbiter.get("state"),
            "arbiter_owner": arbiter.get("owner"),
            "arbiter_restful": arbiter.get("restful"),
            "arbiter_lease": arbiter.get("lease_handle_present"),
            "arbiter_armed": arbiter.get("armed_action"),
            "arbiter_velocity": arbiter.get("velocity"),
            "r3_ready": r3.get("ready"),
            "r3_latched": r3.get("latched"),
            "w260_state": w260.get("state"),
            "active_navigation_goals": safety.get("active_navigation_goals"),
            "dispatch_count": safety.get("dispatch_count"),
            "gt_max_displacement_m": safety.get("gt_max_displacement_m"),
            "violations": safety.get("all_violations"),
            "slots_total": status["inventory"]["counts"]["TOTAL"],
            "slots_checked": status["inventory"]["counts"]["CHECKED"],
        }
        try:
            with (self.evidence / "live_samples.jsonl").open("a", encoding="utf-8") as stream:
                stream.write(json.dumps(record, ensure_ascii=False) + "\n")
        except OSError:
            pass

    def loop(self) -> None:
        while not self.stop_event.is_set():
            self.refresh()
            self.stop_event.wait(0.35)


class Adapter:
    def __init__(self, dest: Path, evidence: Path):
        self.model = LiveModel(dest, evidence)
        self.request_counts = {"GET": 0, "POST": 0, "OTHER": 0, "by_path": {}}
        self.request_lock = threading.Lock()
        self.started_at = None

    def age(self) -> float:
        mono = self.model.built_mono
        return (time.monotonic() - mono) if mono else 10 ** 6

    def counts(self) -> dict:
        with self.request_lock:
            return json.loads(json.dumps(self.request_counts))

    def log_request(self, method: str, path: str, status: int,
                    host: str | None, origin: str | None, length: int) -> None:
        bucket = "GET" if method == "GET" else "POST" if method == "POST" else "OTHER"
        with self.request_lock:
            self.request_counts[bucket] += 1
            key = f"{method} {path}"
            self.request_counts["by_path"][key] = self.request_counts["by_path"].get(key, 0) + 1
        record = {
            "at": utc_now(),
            "method": method,
            "path": path,
            "status": status,
            "host": host,
            "origin": origin,
            "body_length": length,
        }
        try:
            with (self.model.evidence / "requests.jsonl").open("a", encoding="utf-8") as stream:
                stream.write(json.dumps(record, ensure_ascii=False) + "\n")
        except OSError:
            pass


def make_handler(adapter: Adapter, port: int):
    model = adapter.model

    class Handler(BaseHTTPRequestHandler):
        server_version = "w26715s2c1/1.0"

        def local(self) -> bool:
            host = (self.headers.get("Host") or "").lower()
            return host in {f"127.0.0.1:{port}", f"localhost:{port}", f"[::1]:{port}"}

        def write(self, body, kind="application/json; charset=utf-8", status=200, headers=None):
            if isinstance(body, (dict, list)):
                body = json.dumps(body, ensure_ascii=False).encode("utf-8")
            elif isinstance(body, str):
                body = body.encode("utf-8")
            self.send_response(status)
            self.send_header("Content-Type", kind)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.send_header("X-Content-Type-Options", "nosniff")
            self.send_header("Referrer-Policy", "no-referrer")
            self.send_header(
                "Content-Security-Policy",
                "default-src 'self'; script-src 'self'; style-src 'self'; img-src 'self' data:; "
                "connect-src 'self'; frame-ancestors 'none'",
            )
            for key, value in (headers or {}).items():
                self.send_header(key, value)
            self.end_headers()
            try:
                self.wfile.write(body)
            except OSError:
                pass

        def log_message(self, fmt, *args):
            return

        def do_GET(self):
            if not self.local():
                adapter.log_request("GET", urlsplit(self.path).path, 403, self.headers.get("Host"),
                                    self.headers.get("Origin"), 0)
                return self.write({"error": {"code": "HOST_REJECTED",
                                             "message": "只允许本机同源访问。"}}, status=403)
            path = urlsplit(self.path).path
            if path == "/":
                return self.write((WEB / "index.html").read_bytes(), "text/html; charset=utf-8")
            assets = {
                "/static/style.css": ("style.css", "text/css; charset=utf-8"),
                "/static/app.js": ("app.js", "text/javascript; charset=utf-8"),
                "/static/api.js": ("api.js", "text/javascript; charset=utf-8"),
                "/static/mapview.js": ("mapview.js", "text/javascript; charset=utf-8"),
            }
            if path in assets:
                name, kind = assets[path]
                return self.write((WEB / name).read_bytes(), kind)
            if path == "/favicon.ico":
                return self.write(b"", status=204)
            if path == "/camera.jpg":
                return self.serve_camera()
            if path == "/api/s2/health":
                counts = adapter.counts()
                health = model.build_health(model.run_dir, adapter.age(), counts)
                adapter.log_request("GET", path, 200, self.headers.get("Host"),
                                    self.headers.get("Origin"), 0)
                return self.write(health)
            if path in ("/api/s2/context", "/api/s2/status"):
                payload, error = self.payload(path)
                if error is not None:
                    adapter.log_request("GET", path, 503, self.headers.get("Host"),
                                        self.headers.get("Origin"), 0)
                    return self.write({"error": {"code": "LIVE_STALE", "message": error}},
                                      status=503)
                adapter.log_request("GET", path, 200, self.headers.get("Host"),
                                    self.headers.get("Origin"), 0)
                return self.write(payload)
            adapter.log_request("GET", path, 404, self.headers.get("Host"),
                                self.headers.get("Origin"), 0)
            return self.write({"error": {"code": "NOT_FOUND", "message": "未知路径。"}}, status=404)

        def payload(self, path: str):
            if adapter.age() >= SNAPSHOT_MAX_AGE_S:
                return None, "实时快照已过期或 Phase A 尚未进入 STANDBY。"
            with model.lock:
                context, status = model.context, model.status
                error = model.last_error
            if not context or not status:
                return None, error or "实时快照尚未生成。"
            return (context if path.endswith("context") else status), None

        def serve_camera(self):
            run = model.run_dir
            if run is None:
                return self.write({"error": {"code": "CAMERA_UNAVAILABLE",
                                             "message": "实时运行尚未就绪。"}}, status=503)
            state = read_json_safe(run / "state.json", {}) or {}
            if state.get("camera_stamp") is None:
                return self.write({"error": {"code": "CAMERA_UNAVAILABLE",
                                             "message": "相机帧尚未到达。"}}, status=503)
            try:
                data = (run / "camera.jpg").read_bytes()
            except OSError:
                return self.write({"error": {"code": "CAMERA_UNAVAILABLE",
                                             "message": "相机帧文件不存在。"}}, status=503)
            adapter.log_request("GET", "/camera.jpg", 200, self.headers.get("Host"),
                                self.headers.get("Origin"), 0)
            return self.write(data, "image/jpeg")

        def reject_write(self):
            length = int(self.headers.get("Content-Length") or 0)
            path = urlsplit(self.path).path
            adapter.log_request(self.command, path, 405, self.headers.get("Host"),
                                self.headers.get("Origin"), length)
            return self.write(
                {"error": {"code": "READ_ONLY",
                           "message": "W2.67-15-S2-C1 只读联调预检：所有写接口均被禁用。"}},
                status=405,
                headers={"Allow": "GET, HEAD"},
            )

        do_POST = reject_write
        do_PUT = reject_write
        do_PATCH = reject_write
        do_DELETE = reject_write

        def do_HEAD(self):
            if not self.local():
                self.send_response(403)
                self.end_headers()
                return
            path = urlsplit(self.path).path
            self.send_response(200 if path in ("/", "/api/s2/context", "/api/s2/status",
                                               "/api/s2/health") else 404)
            self.send_header("Content-Type", "application/json; charset=utf-8")
            self.send_header("Cache-Control", "no-store")
            self.end_headers()

    return Handler


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--dest", required=True, help="stage_a_run destination directory")
    parser.add_argument("--evidence", required=True, help="directory for request/sample logs")
    parser.add_argument("--port", type=int, default=8890)
    args = parser.parse_args()

    dest = Path(args.dest).resolve()
    evidence = Path(args.evidence).resolve()
    evidence.mkdir(parents=True, exist_ok=True)

    adapter = Adapter(dest, evidence)
    for name in ("requests.jsonl", "live_samples.jsonl", "server_events.jsonl"):
        try:
            (evidence / name).touch()
        except OSError:
            pass
    (evidence / "server_start.json").write_text(json.dumps({
        "at": utc_now(),
        "pid": os.getpid(),
        "dest": str(dest),
        "port": args.port,
        "schema": "w26715.s2.c1.server.1",
        "read_only": True,
        "python": sys.version,
    }, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")

    thread = threading.Thread(target=adapter.model.loop, name="live-refresh", daemon=True)
    thread.start()

    handler = make_handler(adapter, args.port)
    server = ThreadingHTTPServer(("0.0.0.0", args.port), handler)
    server.daemon_threads = True

    def stop(*_):
        adapter.model.stop_event.set()
        threading.Thread(target=server.shutdown, daemon=True).start()

    signal.signal(signal.SIGTERM, stop)
    signal.signal(signal.SIGINT, stop)

    (evidence / "server_events.jsonl").open("a", encoding="utf-8").write(
        json.dumps({"at": utc_now(), "event": "serving", "bind": "0.0.0.0",
                    "port": args.port, "read_only": True}, ensure_ascii=False) + "\n")

    try:
        server.serve_forever(poll_interval=0.25)
    finally:
        server.server_close()
        adapter.model.stop_event.set()
        (evidence / "server_stop.json").write_text(json.dumps({
            "at": utc_now(),
            "pid": os.getpid(),
            "samples": adapter.model.samples_written,
            "requests": adapter.counts(),
            "last_error": adapter.model.last_error,
        }, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

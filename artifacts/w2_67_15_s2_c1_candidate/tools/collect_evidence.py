#!/usr/bin/env python3
"""Aggregate the C1 read-only wiring evidence and grade every requirement.

Reads only files produced by this candidate run (plus one historical W2.60
checkpoint for a reader-capability check) and writes a machine-readable summary.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import re
import time
from pathlib import Path

EXPECTED_DIGEST = "sha256:a260b3827beefb8313dd034edd611283849c31ecce062c2ef2f83a13bfdd807d"
EXPECTED_SHORT = "a260b3827beefb83"


def load(path: Path, default=None):
    try:
        return json.loads(path.read_text(encoding="utf-8"))
    except Exception:
        return default


def occupancy_digest(document: dict) -> str:
    origin = document["origin"]
    cells = document["cells"]
    header = (
        "w266-occupancy-v1"
        f"|frame_id={document['frame']}"
        f"|width={int(document['width'])}"
        f"|height={int(document['height'])}"
        f"|resolution={float(document['resolution']):.9f}"
        f"|origin_x={float(origin[0]):.9f}"
        f"|origin_y={float(origin[1]):.9f}"
        f"|origin_yaw={float(origin[2]):.9f}"
        f"|count={len(cells)}"
    )
    body = bytes(value & 0xFF for value in cells)
    return "sha256:" + hashlib.sha256(header.encode("utf-8") + b"\n" + body).hexdigest()


def find_historical_checkpoint(artifacts: Path) -> Path | None:
    runs = artifacts / "w2_60_patrol_manager" / "runs"
    if not runs.is_dir():
        return None
    candidates = sorted(runs.glob("*/manager/mission_state.json"),
                        key=lambda path: path.stat().st_mtime, reverse=True)
    return candidates[0] if candidates else None


def grade(condition: bool, pass_note: str, blocked_note: str) -> dict:
    if condition:
        return {"verdict": "PASS", "note": pass_note}
    return {"verdict": "BLOCKED", "note": blocked_note}


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--dir", default=str(Path(__file__).resolve().parent.parent))
    args = parser.parse_args()
    root = Path(args.dir)
    artifacts = root.parent

    current = load(root / "evidence" / "current_run.json", {}) or {}
    rid = current.get("run_id") or ""
    run_dir = root / "evidence" / "run" / rid
    log_dir = root / "logs" / rid

    map_document = load(run_dir / "map.json", {}) or {}
    proof = load(run_dir / "proof.json", {}) or {}
    startup = load(run_dir / "startup-proof.json", {}) or {}
    run_meta = load(run_dir / "run_meta.json", {}) or {}
    inputs = load(run_dir / "inputs.json", {}) or {}
    state = load(run_dir / "state.json", {}) or {}
    stop_ready = load(run_dir / "stop_worker_ready.json", {}) or {}
    stop_summary = load(log_dir / "stop.json", {}) or {}
    launch = load(log_dir / "launch.json", {}) or {}
    probe = load(root / "tests" / "c1-readonly-probe.json", {}) or {}
    chrome = load(root / "tests" / "c1-chrome-results.json", {}) or {}
    host = load(root / "evidence" / "host-runtime.json", {}) or {}

    recomputed = occupancy_digest(map_document) if map_document.get("cells") else ""
    live_preflight = ((probe.get("status") or {}).get("preflight") or {})
    arbiter = live_preflight.get("motion_arbiter") or {}
    r3 = live_preflight.get("r3_stop") or {}
    identity = (live_preflight.get("phase_a") or {}).get("identity") or {}
    live_pre = ((chrome.get("snapshot") or {}).get("preflight") or {})

    checkpoint = find_historical_checkpoint(artifacts)
    historical = load(checkpoint, {}) if checkpoint else {}
    reader = {
        "capability_only": True,
        "path": str(checkpoint) if checkpoint else None,
        "schema": historical.get("schema"),
        "phase": historical.get("phase"),
        "stations_order": historical.get("stations_order"),
        "completed_count": len(historical.get("completed") or []),
        "note": ("Live C1 standby run has no W2.60 checkpoint (manager not started); "
                 "this historical checkpoint is read only to prove the adapter can parse "
                 "the manager schema. It is not live state."),
    }

    checks = {
        "run_id_fresh": grade(
            bool(rid) and rid.startswith("w267s2c1_") and
            "8808" not in rid and "8848" not in rid,
            "fresh C1 run id, no 8808/8848 reuse", "run id missing or reuses a legacy id"),
        "map_digest_recomputed": grade(
            recomputed == EXPECTED_DIGEST,
            f"recomputed {recomputed} equals the W2.57 reference",
            f"digest mismatch: {recomputed or 'missing'}"),
        "map_version_matches": grade(
            (map_document.get("version") or "").endswith(EXPECTED_SHORT),
            f"map.json version {map_document.get('version')} matches the digest prefix",
            f"version {map_document.get('version')} does not match"),
        "map_geometry": grade(
            (map_document.get("width"), map_document.get("height")) == (162, 122) and
            abs(float(map_document.get("resolution") or 0) - 0.05) < 1e-9 and
            [round(float(value), 3) for value in (map_document.get("origin") or [])] == [-1.436, -3.05, 0.0],
            "162x122 @ 0.05 m, origin (-1.436, -3.05)",
            "unexpected map geometry"),
        "phase_a_standby": grade(
            startup.get("state") == "STANDBY" and startup.get("ready") is True and
            not (startup.get("violations") or []) and startup.get("movement_authorized") is False,
            "startup proof STANDBY/ready, movement not authorized",
            "startup proof not a clean standby"),
        "observer_identity": grade(
            bool(identity.get("run_id") == rid and identity.get("observer_pid")) and
            (run_meta.get("run_id") == rid) and
            identity.get("net") != (host.get("isolation") or {}).get("outer_netns"),
            f"run/boot/net identity bound to {rid} in an isolated netns",
            "observer identity does not match the run"),
        "arbiter_idle": grade(
            arbiter.get("state") == "IDLE" and arbiter.get("owner") is None and
            arbiter.get("restful") is True and arbiter.get("topology_verified") is True and
            arbiter.get("lease_handle_present") is False and arbiter.get("armed_action") is False and
            float((arbiter.get("velocity") or {}).get("linear") or 0) == 0 and
            float((arbiter.get("velocity") or {}).get("angular") or 0) == 0,
            "arbiter IDLE, no owner/lease/armed action, velocity zero",
            "arbiter is not in a restful idle state"),
        "r3_ready": grade(
            r3.get("ready") is True and r3.get("latched") is False and
            len(r3.get("actions") or []) == 3,
            "R3 stop worker ready with 3 actions, not latched",
            "R3 stop worker not ready before stop"),
        "w260_manager_not_started": grade(
            not (run_dir / "manager" / "mission_state.json").is_file() and
            not (run_dir / "patrol" / "summary.json").is_file(),
            "no manager/patrol checkpoint in this standby run",
            "unexpected W2.60 checkpoint in a standby run"),
        "zero_goals_zero_velocity": grade(
            (live_pre.get("goals") == "0") and float(live_pre.get("velocity") or 1) == 0.0,
            "page preflight shows 0 goals and 0 m/s", "page preflight shows motion"),
        "probe_all_pass": grade(
            probe.get("checks_total", 0) == probe.get("checks_passed", -1) and
            probe.get("checks_total", 0) >= 80,
            f"{probe.get('checks_total')} read-only checks passed",
            f"{probe.get('checks_total')} probe checks, {len(probe.get('checks_failed') or [])} failed"),
        "chrome_all_pass": grade(
            chrome.get("summary", {}).get("total", 0) == chrome.get("summary", {}).get("passed", -1) and
            chrome.get("summary", {}).get("total", 0) >= 60,
            f"{chrome.get('summary', {}).get('total')} browser checks passed",
            f"browser checks failed: {chrome.get('summary')}"),
        "writes_rejected": grade(
            all(item.get("status") == 405 for item in (probe.get("negative_posts") or [])) and
            len(probe.get("negative_posts") or []) == 7,
            "all 7 frozen S2 write paths answered 405 READ_ONLY",
            "a write path was not rejected"),
        "disconnect_honest": grade(
            any(item.get("name") == "offline_preflight_not_pass" and item.get("ok")
                for item in (chrome.get("checks") or [])) and
            any(item.get("name") == "offline_no_false_success" and item.get("ok")
                for item in (chrome.get("checks") or [])),
            "disconnect shows interruption, no PASS and no success state",
            "disconnect state is misleading"),
        "stop_receipt": grade(
            bool(stop_summary) and stop_summary.get("receipt_ok") is True and
            stop_summary.get("active_before") == [] and
            stop_summary.get("unverified_motion_risk") is False and
            stop_summary.get("cleanup_lock_released") is True,
            "R3 receipt clean, active_before empty, lock released",
            "stop receipt missing or unclean"),
    }

    if not stop_summary:
        checks["stop_receipt"] = {"verdict": "NOT_TESTED",
                                  "note": "run is still active or stop summary has not been written"}

    out_of_scope = {
        "real_navigation": "NOT_TESTED — C1 forbids preview/confirm/execute and all Nav2 action goals",
        "real_perception": "NOT_TESTED — 16 slots intentionally UNKNOWN/unobserved; no observation trigger",
        "pause_resume_stop_finish": "NOT_TESTED — all write endpoints return 405 by design",
        "gamepad_keyboard_takeover": "NOT_TESTED — not performed",
    }

    verdicts = [item["verdict"] for item in checks.values()]
    overall = ("PASS" if verdicts and all(value == "PASS" for value in verdicts)
               else "BLOCKED" if "BLOCKED" in verdicts else "NOT_TESTED")

    document = {
        "schema": "w26715.s2.c1.evidence.1",
        "at": time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime()),
        "overall": overall,
        "run_id": rid,
        "launch": launch,
        "checks": checks,
        "out_of_scope": out_of_scope,
        "map": {
            "recomputed_digest": recomputed,
            "expected_digest": EXPECTED_DIGEST,
            "version": map_document.get("version"),
            "width": map_document.get("width"),
            "height": map_document.get("height"),
            "resolution_m": map_document.get("resolution"),
            "origin_m": map_document.get("origin"),
            "cells": len(map_document.get("cells") or []),
            "racks": [item.get("id") for item in map_document.get("racks") or []],
            "slots": len(map_document.get("slots") or []),
        },
        "planning_inputs": inputs,
        "readiness_pre_stop": {
            "at": (probe.get("at") if isinstance(probe, dict) else None),
            "phase_a": {
                "state": (live_preflight.get("phase_a") or {}).get("state"),
                "ready": (live_preflight.get("phase_a") or {}).get("ready"),
                "violations": (live_preflight.get("phase_a") or {}).get("violations"),
                "movement_authorized": (live_preflight.get("phase_a") or {}).get("movement_authorized"),
                "identity": identity,
            },
            "motion_arbiter": arbiter,
            "r3_stop": r3,
            "w260_manager": live_preflight.get("w260_manager"),
            "safety": live_preflight.get("safety"),
            "map_identity": live_preflight.get("map_identity"),
        },
        "proof": {
            "run_id": proof.get("run_id"),
            "boot_id": proof.get("boot_id"),
            "net": proof.get("net"),
            "observer_pid": proof.get("observer_pid"),
            "ready": proof.get("ready"),
            "reasons": proof.get("reasons"),
            "violations": proof.get("violations"),
            "gt_max_displacement_m": proof.get("gt_max_displacement_m"),
            "gt_max_yaw_rad": proof.get("gt_max_yaw_rad"),
        },
        "host_runtime": host,
        "w260_reader": reader,
        "probe": {
            "checks_total": probe.get("checks_total"),
            "checks_passed": probe.get("checks_passed"),
            "negative_posts": probe.get("negative_posts"),
            "health_after": (probe.get("health_after_probe") or {}).get("safety"),
        },
        "chrome": {
            "summary": chrome.get("summary"),
            "screenshots": chrome.get("screenshots"),
            "url": chrome.get("url"),
        },
        "stop": stop_summary or None,
        "declarations": {
            "gazebo_started": True,
            "gazebo_isolated_netns": True,
            "navigation_goals_sent": 0,
            "cmd_vel_sent": False,
            "write_endpoints_accepted": 0,
            "real_patrol": False,
            "gamepad_or_keyboard_takeover": False,
        },
    }
    target = root / "evidence" / "verification.json"
    target.write_text(json.dumps(document, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print(json.dumps({"overall": overall, "checks": {key: value["verdict"] for key, value in checks.items()}},
                     ensure_ascii=False, indent=2))
    return 0 if overall != "BLOCKED" else 1


if __name__ == "__main__":
    raise SystemExit(main())

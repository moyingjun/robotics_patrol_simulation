#!/usr/bin/env python3
"""Strict read-only probe for the W2.67-15-S2-C1 live adapter.

Verifies the two live GET endpoints, the Phase A / W2.60 / Arbiter / R3
readiness payload, and that every frozen S2 write path is rejected with 405.
"""

from __future__ import annotations

import argparse
import json
import time
import urllib.error
import urllib.request
from pathlib import Path

EXPECTED_DIGEST = "sha256:a260b3827beefb8313dd034edd611283849c31ecce062c2ef2f83a13bfdd807d"
SLOT_IDS = [
    "A1-L1-C1", "A1-L1-C2", "A1-L2-C1", "A1-L2-C2",
    "A2-L1-C1", "A2-L1-C2", "A2-L2-C1", "A2-L2-C2",
    "B1-L1-C1", "B1-L1-C2", "B1-L2-C1", "B1-L2-C2",
    "B2-L1-C1", "B2-L1-C2", "B2-L2-C1", "B2-L2-C2",
]
WRITE_PATHS = ["/api/s2/preview", "/api/s2/confirm", "/api/s2/execute",
               "/api/s2/pause", "/api/s2/resume", "/api/s2/stop", "/api/s2/finish"]


class Result:
    def __init__(self):
        self.checks = []

    def check(self, name, ok, detail=""):
        self.checks.append({"name": name, "ok": bool(ok), "detail": detail})
        return bool(ok)


def request(base, path, method="GET", body=None, origin=True, host=None, timeout=8):
    data = None
    headers = {}
    if body is not None:
        data = json.dumps(body).encode("utf-8")
        headers["Content-Type"] = "application/json"
    if origin:
        headers["Origin"] = base
    if host:
        headers["Host"] = host
    req = urllib.request.Request(base + path, data=data, headers=headers, method=method)
    started = time.monotonic()
    try:
        with urllib.request.urlopen(req, timeout=timeout) as response:
            raw = response.read()
            status = response.status
            kind = response.headers.get("Content-Type", "")
    except urllib.error.HTTPError as exc:
        raw = exc.read()
        status = exc.code
        kind = exc.headers.get("Content-Type", "")
    elapsed = time.monotonic() - started
    try:
        payload = json.loads(raw) if raw else None
    except ValueError:
        payload = None
    return {"status": status, "content_type": kind, "payload": payload,
            "elapsed_s": round(elapsed, 4), "bytes": len(raw)}


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--url", default="http://127.0.0.1:8890")
    parser.add_argument("--out", required=True)
    parser.add_argument("--run-id", required=True)
    args = parser.parse_args()
    base = args.url.rstrip("/")
    out = Path(args.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    result = Result()

    health1 = request(base, "/api/s2/health")
    result.check("health_http_200", health1["status"] == 200, str(health1["status"]))
    result.check("health_ok", bool((health1["payload"] or {}).get("ok")),
                 json.dumps((health1["payload"] or {}).get("safety"), ensure_ascii=False))
    health_payload = health1["payload"] or {}
    result.check("health_read_only", health_payload.get("read_only") is True)
    result.check("health_run_id", health_payload.get("run_id") == args.run_id,
                 str(health_payload.get("run_id")))
    result.check("health_posts_before_probe", (health_payload.get("requests") or {}).get("POST") == 0,
                 json.dumps((health_payload.get("requests") or {}), ensure_ascii=False))

    ctx1 = request(base, "/api/s2/context")
    result.check("context_http_200", ctx1["status"] == 200, str(ctx1["status"]))
    context = ctx1["payload"] or {}
    result.check("context_content_type_json", "application/json" in ctx1["content_type"])
    result.check("context_schema", context.get("schema") == "w26715.s2.ui.context.1")
    result.check("context_evidence_live", context.get("evidence_level") == "LIVE",
                 str(context.get("evidence_level")))
    result.check("context_run_id", context.get("run_id") == args.run_id, str(context.get("run_id")))
    result.check("context_digest", context.get("map_digest") == EXPECTED_DIGEST,
                 str(context.get("map_digest")))
    map_doc = context.get("map") or {}
    result.check("map_size", (map_doc.get("width"), map_doc.get("height")) == (162, 122),
                 f"{map_doc.get('width')}x{map_doc.get('height')}")
    result.check("map_resolution_50mm", map_doc.get("resolution_mm") == 50)
    result.check("map_origin", (map_doc.get("origin_x_mm"), map_doc.get("origin_y_mm")) == (-1436, -3050),
                 f"{map_doc.get('origin_x_mm')},{map_doc.get('origin_y_mm')}")
    occupancy = map_doc.get("occupancy") or []
    result.check("map_occupancy_len", len(occupancy) == 162 * 122, str(len(occupancy)))
    result.check("map_occupancy_values", set(occupancy) <= {-1, 0, 100})
    result.check("map_digest_embedded", map_doc.get("map_digest") == EXPECTED_DIGEST)
    home = context.get("home") or {}
    result.check("home_is_origin", (home.get("x_mm"), home.get("y_mm")) == (0, 0), json.dumps(home))
    stations = context.get("stations") or []
    slots = context.get("slots") or []
    racks = context.get("racks") or []
    result.check("four_stations", len(stations) == 4, str(len(stations)))
    result.check("four_racks", len(racks) == 4, str(len(racks)))
    result.check("sixteen_slots", len(slots) == 16, str(len(slots)))
    result.check("slot_ids_exact", sorted(item.get("slot_id") for item in slots) == sorted(SLOT_IDS))
    station_ids = {item.get("id") for item in stations}
    station_slot_map = {item["slot_id"]: item["station_id"] for item in slots}
    result.check("slot_station_known", all(value in station_ids for value in station_slot_map.values()),
                 json.dumps(station_slot_map, ensure_ascii=False))
    association = all(
        set(station.get("slot_ids") or []) ==
        {slot_id for slot_id, station_id in station_slot_map.items() if station_id == station.get("id")}
        and len(station.get("slot_ids") or []) == 4
        for station in stations
    )
    result.check("station_slot_association", association)
    result.check("station_labels_abcd",
                 [item.get("label") for item in sorted(stations, key=lambda x: x.get("display_order", 0))] ==
                 ["A", "B", "C", "D"])
    result.check("home_pose_in_map", all(
        item.get("pose", {}).get("x_mm") is not None for item in stations + slots))

    st1 = request(base, "/api/s2/status")
    result.check("status_http_200", st1["status"] == 200, str(st1["status"]))
    status = st1["payload"] or {}
    result.check("status_schema", status.get("schema") == "w26715.s2.ui.status.1")
    result.check("status_evidence_live", status.get("evidence_level") == "LIVE")
    result.check("status_run_id", status.get("run_id") == args.run_id)
    result.check("status_idle", status.get("status") == "IDLE", str(status.get("status")))
    result.check("status_no_binding", status.get("binding") is None)
    robot = status.get("robot") or {}
    pose = robot.get("pose") or {}
    result.check("robot_pose_near_home",
                 abs(int(pose.get("x_mm", 9999))) <= 50 and abs(int(pose.get("y_mm", 9999))) <= 50,
                 json.dumps(pose))
    inv = status.get("inventory") or {}
    inv_slots = inv.get("slots") or []
    result.check("inventory_16", len(inv_slots) == 16, str(len(inv_slots)))
    result.check("inventory_all_unobserved",
                 all(item.get("state") == "UNKNOWN" and not item.get("checked") for item in inv_slots))
    result.check("inventory_no_occupied_empty",
                 (inv.get("counts") or {}).get("OCCUPIED") == 0 and
                 (inv.get("counts") or {}).get("EMPTY") == 0,
                 json.dumps(inv.get("counts")))
    result.check("inventory_skus_16", all(item.get("sku_name") for item in inv_slots))
    pre = status.get("preflight") or {}
    pa = pre.get("phase_a") or {}
    result.check("phase_a_standby", pa.get("state") == "STANDBY", str(pa.get("state")))
    result.check("phase_a_ready", pa.get("ready") is True)
    result.check("phase_a_no_reasons", not pa.get("reasons"), json.dumps(pa.get("reasons")))
    result.check("phase_a_no_violations", not pa.get("violations"), json.dumps(pa.get("violations")))
    result.check("phase_a_lifecycle_active", bool((pa.get("checks") or {}).get("lifecycle_active")))
    result.check("phase_a_nav_servers", bool((pa.get("checks") or {}).get("nav_servers")))
    result.check("phase_a_movement_false", pa.get("movement_authorized") is False)
    result.check("phase_a_identity_run", (pa.get("identity") or {}).get("run_id") == args.run_id)
    result.check("phase_a_identity_observer",
                 (pa.get("identity") or {}).get("observer_pid") is not None)
    startup = pa.get("startup_proof") or {}
    result.check("startup_proof_standby", startup.get("state") == "STANDBY" and startup.get("ready") is True)
    result.check("permit_absent", (pa.get("permit") or {}).get("present") is False)
    result.check("admission_absent", (pa.get("admission") or {}).get("present") is False)
    map_id = pre.get("map_identity") or {}
    result.check("map_version_matches", map_id.get("version_matches_digest") is True)
    result.check("map_matches_w257_reference", map_id.get("matches_w257_reference") is True)
    result.check("planning_config_hashes",
                 all((pre.get("planning_config") or {}).get(key, {}).get("sha256")
                     for key in ("nav", "map", "world", "robot", "urdf", "bridge")),
                 json.dumps(list((pre.get("planning_config") or {}).keys())))
    w260 = pre.get("w260_manager") or {}
    result.check("w260_not_started", w260.get("state") == "NOT_STARTED", str(w260.get("state")))
    result.check("w260_no_checkpoint", w260.get("checkpoint_present") is False)
    ma = pre.get("motion_arbiter") or {}
    result.check("arbiter_ready", ma.get("ready") is True)
    result.check("arbiter_restful", ma.get("restful") is True)
    result.check("arbiter_owner_null", ma.get("owner") is None, str(ma.get("owner")))
    result.check("arbiter_idle", ma.get("state") == "IDLE", str(ma.get("state")))
    result.check("arbiter_topology_verified", ma.get("topology_verified") is True)
    result.check("arbiter_no_lease", ma.get("lease_handle_present") is False)
    result.check("arbiter_not_armed", ma.get("armed_action") is False)
    result.check("arbiter_velocity_zero",
                 float((ma.get("velocity") or {}).get("linear") or 0) == 0 and
                 float((ma.get("velocity") or {}).get("angular") or 0) == 0,
                 json.dumps(ma.get("velocity")))
    r3 = pre.get("r3_stop") or {}
    result.check("r3_ready", r3.get("ready") is True)
    result.check("r3_three_actions", len(r3.get("actions") or []) == 3, json.dumps(r3.get("actions")))
    result.check("r3_not_latched", r3.get("latched") is False)
    safety = pre.get("safety") or {}
    result.check("zero_active_goals", safety.get("active_navigation_goals") == 0)
    result.check("zero_dispatch", safety.get("dispatch_count") == 0)
    result.check("no_active_uuid", safety.get("active_uuid") is None)
    result.check("no_plan", safety.get("plan_present") is False)
    result.check("stationary", safety.get("stationary") is True)
    result.check("zero_velocity", float((safety.get("robots_velocity") or {}).get("linear_mps") or 0) == 0)
    result.check("gt_displacement_small",
                 abs(float(safety.get("gt_max_displacement_m") or 0)) < 0.002,
                 str(safety.get("gt_max_displacement_m")))
    result.check("camera_live", bool(status.get("camera")) and status["camera"].get("current") is True,
                 json.dumps(status.get("camera")))

    time.sleep(1.6)
    st2 = request(base, "/api/s2/status")
    result.check("status_live_refresh",
                 (st1["payload"] or {}).get("updated_at") != (st2["payload"] or {}).get("updated_at"),
                 f"{(st1['payload'] or {}).get('updated_at')} -> {(st2['payload'] or {}).get('updated_at')}")

    negative = []
    bodies = {
        "/api/s2/preview": {"run_id": args.run_id, "map_digest": EXPECTED_DIGEST,
                            "polygon": [{"x_mm": 450, "y_mm": -2150},
                                        {"x_mm": 4750, "y_mm": -2150},
                                        {"x_mm": 4750, "y_mm": 2150}]},
        "/api/s2/confirm": {"binding": {}},
        "/api/s2/execute": {"binding": {}, "confirmation_id": "probe-never"},
        "/api/s2/pause": {"run_id": args.run_id, "execution_id": "probe-never"},
        "/api/s2/resume": {"run_id": args.run_id, "execution_id": "probe-never"},
        "/api/s2/stop": {"run_id": args.run_id},
        "/api/s2/finish": {"run_id": args.run_id},
    }
    for path in WRITE_PATHS:
        response = request(base, path, method="POST", body=bodies[path])
        code = ((response["payload"] or {}).get("error") or {}).get("code")
        negative.append({"path": path, "status": response["status"], "code": code})
        result.check(f"post_405{path}".replace("/", "_"), response["status"] == 405 and code == "READ_ONLY",
                     f"{response['status']} {code}")
    response = request(base, "/api/s2/context", method="POST", body={})
    result.check("post_405_context", response["status"] == 405,
                 f"{response['status']} {((response['payload'] or {}).get('error') or {}).get('code')}")
    response = request(base, "/api/s2/preview")
    result.check("get_write_path_404", response["status"] == 404, str(response["status"]))
    response = request(base, "/definitely-not-a-path")
    result.check("unknown_path_404", response["status"] == 404, str(response["status"]))
    response = request(base, "/api/s2/health", host="evil.example:8890")
    result.check("host_rejected", response["status"] == 403, str(response["status"]))

    health2 = request(base, "/api/s2/health")
    health2_payload = health2["payload"] or {}
    result.check("still_standby_after_posts", health2_payload.get("phase_a_state") == "STANDBY")
    result.check("still_zero_after_posts",
                 (health2_payload.get("safety") or {}).get("active_navigation_goals") == 0 and
                 (health2_payload.get("safety") or {}).get("dispatch_count") == 0)
    result.check("post_counter_records_probe",
                 (health2_payload.get("requests") or {}).get("POST") >= 8,
                 json.dumps(health2_payload.get("requests"), ensure_ascii=False))

    passed = sum(1 for item in result.checks if item["ok"])
    document = {
        "schema": "w26715.s2.c1.readonly_probe.1",
        "at": time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime()),
        "url": base,
        "run_id": args.run_id,
        "expected_digest": EXPECTED_DIGEST,
        "checks_total": len(result.checks),
        "checks_passed": passed,
        "checks_failed": [item for item in result.checks if not item["ok"]],
        "checks": result.checks,
        "negative_posts": negative,
        "context": context,
        "status": status,
        "health_before_probe": health_payload,
        "health_after_probe": health2_payload,
        "declarations": {
            "gazebo_started_by_probe": False,
            "ros2_started_by_probe": False,
            "motion_commands_sent": False,
            "write_endpoints_accepted": 0,
        },
    }
    out.write_text(json.dumps(document, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print(json.dumps({"checks_total": len(result.checks), "checks_passed": passed,
                      "failed": document["checks_failed"]}, ensure_ascii=False, indent=2))
    return 0 if passed == len(result.checks) else 1


if __name__ == "__main__":
    raise SystemExit(main())

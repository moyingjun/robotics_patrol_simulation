"""Check the archived Chrome, Nav2, Motion Arbiter and Gazebo evidence offline."""
from collections import Counter
import json
from math import atan2, dist, pi, remainder
from pathlib import Path
import sys


def load(path):
    return json.loads(path.read_text(encoding="utf-8-sig"))


def rows(path):
    with path.open(encoding="utf-8-sig") as source:
        return [json.loads(line) for line in source if line.strip()]


def yaw(row):
    x, y, z, w = (row["q"][key] for key in "xyzw")
    return atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


def in_window(series, start, end):
    return [row for row in series if start <= row["monotonic"] <= end]


def verify(directory):
    browser = load(directory / "chrome-acceptance.json")
    tests = {entry["id"]: entry["proof"] for entry in browser["evidence"] if entry["ok"]}
    assert set(tests) == {f"T{i}" for i in range(1, 11)} and not browser["errors"]
    events = rows(directory / "operator-events.jsonl")
    trans = rows(directory / "telemetry.jsonl")
    gt = rows(directory / "gt.jsonl")
    scene = load(directory / "map.json")
    shutdown = load(directory / "cleanup.json")
    startup = load(directory / "startup-proof.json")
    stop = load(directory / "control/cancel_result.json")
    assert startup["state"] == "STANDBY" and not startup["movement_authorized"]
    assert startup["arbiter"]["owner"] is None and not startup["arbiter"]["armed_action"]
    assert shutdown == {"lock_released": True, "remaining_token_pids": [], "error": None}
    assert all(row["run_id"] == directory.name for row in events)
    assert len({row["plan_id"] for row in events if row["event"] == "confirmed"}) == 4
    dispatches = [r for r in events if r["event"] == "dispatch"]
    terminals = {r["uuid"]: r for r in events if r["event"] == "action_terminal"}
    actual = {r["uuid"]: r for r in events if r["event"] == "executed_path_bound"}
    assert len(dispatches) == len({r["uuid"] for r in dispatches}) == 4
    assert len({r["plan_id"] for r in dispatches}) == 4
    for row in dispatches:
        confirmed = load(directory / f"confirmed-{row['plan_id']}.json")
        assert row["plan_hash"] == confirmed["plan_hash"] and confirmed["confirmed"]
        assert confirmed["monotonic"] <= row["monotonic"] < actual[row["uuid"]]["monotonic"]
        assert actual[row["uuid"]]["planner"] == "planner_server"
    for row in events:
        if row["event"] == "preview" and row["monotonic"] < dispatches[0]["monotonic"]:
            assert row["dispatches"] == 0

    arrivals = []
    for event in (tests["T5"]["settle"], tests["T9"]["replanned"]):
        uuid, goal = event["uuid"], event["goal"]
        assert terminals[uuid]["status"] == event["terminal"] == 4
        settle = in_window(gt, event["joint_start"], event["joint_end"])
        assert len(settle) > 5 and event["joint_window_s"] >= 2
        final = settle[-1]
        x = final["xyz"].get("x", 0) + scene["datum"][0]
        y = final["xyz"].get("y", 0) + scene["datum"][1]
        error = dist((x, y), (goal["x"], goal["y"]))
        yaw_error = abs(remainder(yaw(final) + scene["datum"][2] - goal["yaw"], 2 * pi))
        assert error <= .10 and yaw_error <= .15
        speeds = [r for r in in_window(trans, event["joint_start"], event["joint_end"])
                  if r["event"] == "velocity" and r["topic"] == "/cmd_vel"]
        odom = [r for r in in_window(trans, event["joint_start"], event["joint_end"]) if r["event"] == "odom"]
        assert len(speeds) > 5 and all(max(map(abs, s["linear"] + s["angular"])) <= 1e-6 for s in speeds)
        arrivals.append({"uuid": uuid, "gt_position_error_m": error, "gt_yaw_error_rad": yaw_error,
                         "joint_s": event["joint_window_s"], "independent_cmd_samples": len(speeds),
                         "independent_odom_samples": len(odom), "independent_gt_samples": len(settle)})

    blocked, resumed = tests["T9"]["blocked"], tests["T9"]["replanned"]
    canceled_uuid = blocked["uuid"]
    obstacle = next(r for r in events if r["event"] == "gazebo_obstacle_requested")
    invalid = next(r for r in events if r["event"] == "route_invalidated" and r["uuid"] == canceled_uuid)
    ack = next(r for r in events if r["event"] == "cancel_ack" and r["uuid"] == canceled_uuid)
    detour = next(r for r in dispatches if r["uuid"] == resumed["uuid"])
    rec = load(directory / f"confirmed-{detour['plan_id']}.json")
    assert obstacle["uuid"] == canceled_uuid and obstacle["monotonic"] < invalid["monotonic"] < ack["monotonic"]
    assert ack["return_code"] == 0 and ack["canceled"] == [canceled_uuid]
    assert terminals[canceled_uuid]["status"] == 5
    assert terminals[canceled_uuid]["monotonic"] < blocked["joint_start"] < blocked["joint_end"] < rec["monotonic"]
    assert actual[canceled_uuid]["path_hash"] != actual[resumed["uuid"]]["path_hash"]
    assert "Entity creation successful." in (directory / "fixture-spawn.log").read_text(encoding="utf-8")
    box_x, box_y = obstacle["map_xy"]
    recovery_gt = in_window(gt, detour["monotonic"], resumed["joint_end"])
    clearance = min(dist(
        (max(0, abs(g["xyz"].get("x", 0) + scene["datum"][0] - box_x) - .21),
         max(0, abs(g["xyz"].get("y", 0) + scene["datum"][1] - box_y) - .26)), (0, 0))
        for g in recovery_gt)

    stop_uuid = tests["T8"]["uuid"]
    assert stop["ok"] and stop["phase"] == "STOPPED_SETTLED" and stop["joint_window_s"] >= 2
    assert stop_uuid in stop["active_before"] and stop["action_results"][stop_uuid] == 5
    assert not stop["remaining_active"]
    assert any(stop_uuid in row["goals_canceling"] and row["return_code"] == 0 for row in stop["cancels"])
    assert stop["cmd_vel_publishers"] == ["collision_monitor"]

    return {"run_id": directory.name, "browser": browser["browser"], "tests_passed": sorted(tests),
            "dispatch_count": len(dispatches), "arrivals": arrivals,
            "obstacle": {"map_xy": obstacle["map_xy"], "canceled_uuid": canceled_uuid,
                         "recovered_uuid": resumed["uuid"], "joint_before_confirmation_s": blocked["joint_window_s"],
                         "gt_center_min_box_clearance_m": clearance},
            "stop": {"uuid": stop_uuid, "terminal": stop["action_results"][stop_uuid],
                     "phase": stop["phase"], "joint_window_s": stop["joint_window_s"]},
            "map": {k: scene[k] for k in ("version", "origin", "resolution", "width", "height", "datum")},
            "telemetry_event_counts": dict(Counter(row["event"] for row in trans)), "cleanup": shutdown}


if __name__ == "__main__":
    print(json.dumps(verify(Path(sys.argv[1])), ensure_ascii=True, indent=2))

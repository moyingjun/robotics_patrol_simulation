"""Check the order, source frames, inventory, and physical stop of an archived C3 run."""
import json
from pathlib import Path
import sys


def read(path):
    return json.loads(path.read_text(encoding="utf-8"))


def lines(path):
    with path.open(encoding="utf-8") as stream:
        return [json.loads(line) for line in stream]


def check(run):
    mission = read(run / "mission_result.json")
    report = read(run / "patrol/summary.json")
    inventory = read(run / "inventory.json")
    stop = read(run / "control/cancel_result.json")
    cleanup = read(run / "cleanup.json")
    gate = read(run / "c2-preflight.json")
    mode = mission["mode"]
    expect = ["obs_A1"] if mode == "smoke" else ["obs_A1", "obs_A2", "obs_B1", "obs_B2"]
    commits = [r for r in lines(run / "patrol/phase-a.jsonl") if r["event"] == "inventory_committed"]
    starts = [r for r in lines(run / "patrol/phase-a.jsonl") if r["event"] == "observation_start"]
    legs = [read(p) for p in sorted((run / "patrol").glob("leg_*.json"))]
    passed = [leg for leg in legs if leg["ok"] and not leg.get("via_home")]
    source = {r["seq"]: r for r in lines(run / "vision/records.jsonl")}
    used = lines(run / "patrol/accepted_frames.jsonl")
    metadata = {r["file"]: r for r in lines(run / "patrol/raw/meta.jsonl")}
    station_map = {row["station"]: row for row in read(run / "station_mapping.json")["stations"]}
    windows = []
    for status in report["stations"]:
        name = status["station"]
        window = status.get("window") or {}
        if not window:
            continue
        frames = read(run / "patrol" / window["window_file"])
        slots = set(station_map[name]["slots"])
        raw_rows = [metadata[name] for name in window["raw_files"] if name in metadata]
        proof = {
            "unique_image_timestamps": len({row["sim_stamp"] for row in frames}) == len(frames),
            "source_aruco_records": all(row["seq"] in source and row["tf"]["ok"]
                                  and row["sim_stamp"] == source[row["seq"]]["sim_stamp"]
                                  and row["tf"] == source[row["seq"]]["tf"]
                                  and row["markers"] == [m for m in source[row["seq"]]["markers"]
                                                       if m["observed_slot"] in slots]
                                  and set(row["decidable_slots"]) <= slots
                                  for row in frames),
            "inside_observation_window": all(window["t0_sim"] <= row["sim_stamp"] <= window["t1_sim"]
                                               for row in frames),
            "raw_camera_files": len(raw_rows) == window["raw_saved"] >= 1
                              and all(window["t0_sim"] - .001 <= row["image_stamp_sim"] <= window["t1_sim"] + .001
                                      and (run / "patrol" / "raw" / row["file"]).stat().st_size > 0
                                      for row in raw_rows),
            "camera_and_perception": len(frames) == window["frames"] >= 8 and bool(window["marker_ids"]),
            "w260_done": status["manager"]["state"] == "DONE",
        }
        windows.append({"station": name, "checks": proof, "frames": len(frames),
                        "raw": len(raw_rows), "marker_ids": window["marker_ids"]})
    checks = {
        "preflight": gate["ok"] and all(row["ok"] for row in gate["checks"].values()),
        "station_order": mission["stations"] == expect and [leg["to"] for leg in passed] == expect + ["HOME"],
        "navigation_evidence": bool(passed) and all(all(leg["checks"].values()) for leg in passed),
        "physical_settle_before_observation": len(starts) == len(expect)
                                             and all(start["monotonic"] > leg["settle_official"]["joint_end"]
                                                     for start, leg in zip(starts, passed)),
        "observation_and_inventory_before_next_dispatch": [row["station"] for row in commits] == expect
                and all(row["monotonic"] < leg["action"]["dispatch_monotonic"] for row, leg in zip(commits, passed[1:])),
        "all_windows": [row["station"] for row in windows] == expect
                     and all(all(row["checks"].values()) for row in windows),
        "accepted_frames_count": len(used) == inventory["frames_used"] == sum(row["frames"] for row in windows),
        "inventory_in_scope": mission["mission_ok"] and not mission["unknown_in_scope"],
        "known_scene_identity_assignment": (inventory["identity_counts"] == {"VERIFIED": 10}
                                            and inventory["counts"] == {"OCCUPIED": 10, "EMPTY": 6, "UNKNOWN": 0}
                                            and not inventory["anomalies"]) if mode == "full"
                                           else inventory["identity_counts"].get("VERIFIED") == 3,
        "mission_and_home": report["state"] == "COMPLETED" and bool(report["manager"]["checkpoint_ok"])
                          and bool(mission["home"]["ok"]) and bool(passed[-1]["checks"]["control_released"]),
        "stop": stop["ok"] and stop["phase"] == "STOPPED_SETTLED"
              and not stop["remaining_active"] and not stop["unverified_motion_risk"],
        "cleanup": cleanup["lock_released_and_reacquired"] and not cleanup["failure"]
                 and not cleanup["stop_error"] and not cleanup["private_listeners_after"]
                 and not cleanup["remaining_token_pids"],
    }
    return {"status": "PASS" if all(checks.values()) else "PARTIAL", "run_id": run.name,
            "mode": mode, "checks": checks, "windows": windows}


if __name__ == "__main__":
    result = check(Path(sys.argv[1]))
    print(json.dumps(result, ensure_ascii=False, indent=2))
    raise SystemExit(int(result["status"] != "PASS"))

"""Copy the minimum read-only live data from the private WSL run to its evidence directory."""
import json
from pathlib import Path
import sys
from time import sleep, time

from contract import load_route
from driver_c2 import read_json, write_json


def copy_atomic(source, target):
    temp = target.with_name(f".{target.name}.tmp")
    temp.write_bytes(source.read_bytes())
    temp.replace(target)


def run_feed(run, dest):
    _, mapping, _ = load_route()
    map_version = None
    camera_stamp = None
    last_pose = None
    while True:
        nav = read_json(run / "state.json", {})
        if nav:
            try:
                if map_version != nav["map_version"]:
                    copy_atomic(run / "map.json", dest / "live_map.json")
                    map_version = nav["map_version"]
                if nav.get("camera_stamp") is not None and nav["camera_stamp"] != camera_stamp:
                    copy_atomic(run / "camera.jpg", dest / "live_camera.jpg")
                    camera_stamp = nav["camera_stamp"]
                last_pose = nav.get("pose") or last_pose
                state = read_json(run / "manager/mission_state.json", {})
                inv = read_json(run / "inventory.json", {})
                legs = [read_json(path, {}) for path in sorted((run / "patrol").glob("leg_*.json"))]
                write_json(dest / "live_state.json", {
                    "run_id": run.name, "sample_utc": time(), "map_version": map_version,
                    "pose": last_pose, "pose_fresh": bool(nav.get("pose")),
                    "camera_stamp": camera_stamp, "camera_fresh": nav.get("camera_stamp") is not None,
                    "nav_phase": nav["phase"], "owner": nav.get("owner"), "restful": nav.get("restful"),
                    "velocity": nav.get("velocity"), "stop": nav.get("stop"),
                    "plan": (nav.get("plan") or {}).get("path", []), "trajectory": nav.get("trajectory", []),
                    "completed_tracks": [leg["trajectory"] for leg in legs if leg.get("ok")],
                    "mapping": mapping, "phase": state.get("phase"),
                    "stations": {name: row["state"] for name, row in state.get("stations", {}).items()},
                    "completed": state.get("completed", []), "home": state.get("home_leg"),
                    "active_observation": read_json(run / "patrol/active_window.json"),
                    "inventory": {key: inv[key] for key in
                                  ("counts", "identities", "identity_counts", "anomalies", "observations", "unknown_slots")
                                  if key in inv} | {"slots": [
                                      {key: row[key] for key in ("slot_id", "state", "object_id", "unknown_reason")}
                                      for row in inv.get("slots", [])]},
                })
            except OSError:
                # A concurrent Windows read may briefly prevent a replace on the shared mount.
                pass
        sleep(0.45)


if __name__ == "__main__":
    try:
        run_feed(*map(Path, sys.argv[1:]))
    except KeyboardInterrupt:
        pass

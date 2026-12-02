"""Candidate paths and the run-scoped standby proof contract."""
from hashlib import sha256
import json
import os
from pathlib import Path
import socket
import sys
from time import monotonic

HERE = Path(__file__).resolve().parent
ART = HERE.parent
PROJECT = ART.parent
CLOSEOUT = ART / "w2_67_08R3_closeout"
LOCK = Path(os.environ.get("W268_STACK_LOCK", "/tmp/w260_stack.lock"))
TELEOP_HASH = "f957ecb7ff01a272357709ec9d232537d41aebd1cedcff75d2061662f8c01edd"
PROOF_AGE = 0.5
ACTIONS = {"/navigate_to_pose", "/navigate_through_poses", "/follow_waypoints"}
LIFECYCLE = {"amcl", "map_server", "planner_server", "controller_server",
             "bt_navigator", "behavior_server", "velocity_smoother", "collision_monitor",
             "waypoint_follower", "smoother_server"}


def pinned_runtime():
    sys.path.insert(0, str(CLOSEOUT))
    import runtime
    expected = HERE / "vendor/teleop.py"
    sys.path.insert(0, str(expected.parent))
    if file_hash(expected) != TELEOP_HASH:
        raise RuntimeError("teleop.py does not match the reviewed baseline")
    import teleop
    actual = Path(teleop.__file__).resolve(strict=True)
    if actual != expected:
        raise RuntimeError(f"unexpected teleop.py: {actual}")
    return runtime, actual


def file_hash(path):
    with path.open("rb") as stream:
        return sha256(stream.read()).hexdigest()


def read_json(path):
    return json.loads(path.read_text(encoding="utf-8"))


def atomic_json(path, value):
    temp = path.with_name(f".{path.name}.{os.getpid()}.tmp")
    temp.write_text(json.dumps(value, ensure_ascii=False, allow_nan=False) + "\n", encoding="utf-8")
    temp.replace(path)


def process_start(pid):
    return Path(f"/proc/{pid}/stat").read_text().rsplit(")", 1)[1].split()[19]


def namespace(pid, kind):
    return os.readlink(f"/proc/{pid}/ns/{kind}")


def motion_state(path, run_id):
    with socket.socket(socket.AF_UNIX) as connection:
        connection.settimeout(0.15)
        connection.connect(str(path))
        connection.sendall(json.dumps({"op": "state", "run_id": run_id}).encode() + b"\n")
        with connection.makefile("rb") as stream:
            return json.loads(stream.readline(16384))


def guard_result(meta, proof, now, latch=False):
    """Check proof identity before using any of its positive readiness claims."""
    if latch:
        return "STOP_LATCHED"
    if any(proof.get(key) != meta[key] for key in ("run_id", "boot_id", "net", "observer_pid", "observer_start")):
        return "WRONG_RUN"
    if not 0 <= now - proof.get("monotonic", -1) < PROOF_AGE:
        return "PROOF_EXPIRED"
    if proof.get("violations"):
        return "ISOLATION_VIOLATION"
    return "STANDBY" if proof.get("ready") is True else "WAITING"


def current_status(run):
    try:
        meta = read_json(run / "run_meta.json")
        if (meta["run_id"] != run.name or process_start(meta["pid"]) != meta["supervisor_start"]
                or namespace(meta["pid"], "net") != meta["net"]):
            return {"state": "WRONG_RUN", "ready": False, "operable": False}
        receipt = run / "control/cancel_result.json"
        if receipt.is_file():
            settled = read_json(receipt)
            return {"state": settled["phase"], "ready": False, "operable": False}
        if (run / "control/stop_state.json").exists():
            return {"state": "STOP_LATCHED", "ready": False, "operable": False}
        if process_start(meta["observer_pid"]) != meta["observer_start"]:
            return {"state": "WRONG_RUN", "ready": False, "operable": False}
        proof = read_json(run / "proof.json")
        state = guard_result(meta, proof, monotonic())
        return {**proof, "state": state, "ready": state == "STANDBY",
                "operable": state == "STANDBY", "movement_authorized": False}
    except (OSError, ValueError, KeyError, TypeError):
        return {"state": "WAITING_OR_OFFLINE", "ready": False, "operable": False}


if __name__ == "__main__":
    if len(sys.argv) != 2:
        raise SystemExit("usage: python3 -B common.py LIVE_RUN_DIRECTORY")
    print(json.dumps(current_status(Path(sys.argv[1]).resolve()), ensure_ascii=False, indent=2))

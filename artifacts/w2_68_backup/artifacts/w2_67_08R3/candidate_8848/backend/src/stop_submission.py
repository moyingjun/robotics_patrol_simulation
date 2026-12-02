"""Serialize the candidate's ROS submission with its existing run STOP latch."""

from contextlib import contextmanager
import json
import os
from pathlib import Path
from uuid import uuid4

from w266_stop_control import write_record


@contextmanager
def submission_lock(run_dir):
    import fcntl

    control = Path(run_dir) / "control"
    control.mkdir(exist_ok=True)
    with (control / "motion_submission.lock").open("ab") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        yield control


def start_goal(run_dir, action, send):
    with submission_lock(run_dir) as control:
        run = control.parent
        meta = json.loads((run / "run_meta.json").read_text(encoding="utf-8"))
        if (meta.get("run_id") != run.name or meta.get("state") != "READY" or not meta.get("run_token")
                or meta["run_token"] != os.environ.get("W266_RUN_TOKEN")):
            raise RuntimeError("motion submission is outside the active run")
        if (control / "stop_state.json").exists():
            raise RuntimeError("STOP is latched for this run")
        goal = uuid4()
        record = control / "submissions" / f"{goal.hex}.json"
        write_record(record, {"action": action, "uuid": goal.hex, "state": "PENDING"})
        # A submission exception leaves an unresolved UUID for the verifier.
        return record, send(goal)


def update_goal(record, state):
    goal = json.loads(record.read_text(encoding="utf-8"))
    write_record(record, {**goal, "state": state})


def outstanding(run_dir, actions):
    pending, accepted = set(), set()
    root = Path(run_dir) / "control" / "submissions"
    for path in root.glob("*.json"):
        goal = json.loads(path.read_text(encoding="utf-8"))
        action, uuid, state = goal["action"], goal["uuid"], goal["state"]
        if (action not in actions or uuid != path.stem or len(bytes.fromhex(uuid)) != 16
                or state not in {"PENDING", "ACCEPTED", "REJECTED", "FINISHED"}):
            raise ValueError("invalid Action submission record")
        if state == "PENDING":
            pending.add((action, uuid))
        elif state == "ACCEPTED":
            accepted.add((action, uuid))
    return pending, accepted

"""Stage 2 keyboard adapter for the frozen Arbiter and snapshot producer."""
import json
import os
from pathlib import Path
import runpy
import sys
from time import monotonic

HERE = Path(__file__).resolve().parent
PHASE1 = HERE.parent / "simulation_standby"
sys.path.insert(0, str(PHASE1))

from common import ART, LOCK, atomic_json, file_hash, pinned_runtime, process_start, read_json

runtime, teleop_path = pinned_runtime()
sys.path.insert(0, str(ART / "workbench_runtime"))
import fcntl
import control_binding
from motion import Denied, Owner

HELD_S = 0.5
DIRECTIONS = {"KeyW", "KeyA", "KeyS", "KeyD", "ArrowUp", "ArrowLeft", "ArrowDown", "ArrowRight"}
MODIFIERS = {"Shift", "Control"}


class KeyboardIO(control_binding.MotionIO):
    def __init__(self, node, run):
        self.meta = read_json(run / "run_meta.json")
        self.deadline = None
        self.keys = frozenset()
        self.edge = -1
        self.seq = -1
        atomic_json(run / "teleop-loaded.json", {"path": str(teleop_path), "sha256": file_hash(teleop_path)})
        super().__init__(node, run)

    def owns_stack_lock(self):
        try:
            pid = self.meta["pid"]
            if process_start(pid) != self.meta["supervisor_start"]:
                return False
            args = Path(f"/proc/{pid}/cmdline").read_bytes().split(b"\0")
            if not any(a.endswith(b"/keyboard_run.py") for a in args) or self.run.name.encode() not in args:
                return False
            if not os.path.samestat(Path(f"/proc/{pid}/fd/{self.meta['lock_fd']}").stat(), LOCK.stat()):
                return False
            with LOCK.open("rb") as lock:
                try:
                    fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
                except BlockingIOError:
                    return True
            return False
        except OSError:
            return False

    def expire_held(self, now):
        if self.deadline is not None and now >= self.deadline:
            self.event("keyboard_intent_expired", deadline=self.deadline, edge=self.edge)
            self.deadline, self.keys = None, frozenset()
            if self.lease and self.engine.state()["owner"] == "TELEOP":
                self.engine.release(self.lease)

    def tick(self):
        with self.guard:
            self.expire_held(monotonic())
            super().tick()

    def command(self, data):
        with self.guard:
            kind = data.get("op")
            if kind == "state":
                return {**super().command(data), "movement_input_deadline": self.deadline,
                        "topology_verified": self.topology.verified(),
                        "lease_handle_present": self.lease is not None, "armed_action": self.nav is not None}
            now = monotonic()
            self.expire_held(now)
            if data.get("run_id") != self.run.name or (self.run / "control/stop_state.json").exists():
                raise Denied("run mismatch or STOP latched")
            if kind == "nav_arm":
                owner = self.engine.state()["owner"]
                if owner == "TELEOP":
                    # Task-mode admission is tested against the same frozen exclusive lease.
                    self.event("mode_conflict_probe", mode=data.get("mode"), existing_owner=owner)
                    return super().command(data)
                raise Denied("navigation is disabled in the keyboard acceptance instance")
            if kind == "claim":
                self.lease = self.teleop.claim(self.run_key, "keyboard", data["client"])
                self.deadline, self.keys, self.edge, self.seq = None, frozenset(), -1, -1
                self.event("teleop_claim", source="keyboard")
                return {"ok": True, "token": self.lease.token}
            if not (self.lease and self.lease.owner is Owner.TELEOP and self.lease.token == data.get("token")
                    and self.engine.state()["owner"] == "TELEOP"):
                raise Denied("inactive keyboard lease")
            if kind == "release":
                self.engine.release(self.lease)
                self.deadline, self.keys = None, frozenset()
                self.event("teleop_release", reason=data.get("reason"))
                return {"ok": True}
            seq = data["seq"]
            if type(seq) is not int or seq <= self.seq or type(data["edge"]) is not int:
                raise Denied("repeated or out-of-order keyboard frame")
            if kind == "kb_edge":
                keys = data["keys"]
                if (data["edge"] != self.edge + 1 or not isinstance(keys, list)
                        or any(not isinstance(key, str) or key not in DIRECTIONS | MODIFIERS for key in keys)):
                    raise Denied("invalid keyboard edge")
                keys = frozenset(keys)
                if not keys & DIRECTIONS:
                    self.deadline = None
                elif self.deadline is None:
                    self.deadline = now + HELD_S
                self.keys, self.edge = keys, data["edge"]
                self.event("keyboard_edge", edge=self.edge, keys=sorted(keys), deadline=self.deadline)
            elif kind != "kb_tick" or data["edge"] != self.edge:
                raise Denied("no matching keyboard intent")
            self.seq = seq
            self.teleop.keyboard(self.lease, seq, self.keys, focused=True, armed=True)
            return {"ok": True, "deadline": self.deadline}


control_binding.MotionIO = KeyboardIO
sys.modules["arbiter"] = control_binding
sys.path.insert(0, str(ART / "mission_ui"))
runpy.run_path(str(ART / "mission_ui/arbiter11.py"), run_name="__main__")

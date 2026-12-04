"""Bind the original arbiter to a signed phase A operation and time-bounded path evidence."""
import fcntl
import os
from pathlib import Path
import runpy
import sys
from threading import Thread
from time import monotonic

from shared import ARTIFACTS, atomic_json, read_json
from common import LOCK, file_hash, pinned_runtime, process_start

runtime, teleop_path = pinned_runtime()
sys.path.insert(0, str(ARTIFACTS/"workbench_runtime"))
import control_binding
from motion import Denied


class MapIO(control_binding.MotionIO):
    def __init__(self, node, run):
        self.meta = read_json(run/"run_meta.json")
        self.permit = None
        self.enabled = False
        atomic_json(run/"teleop-loaded.json", {"path": str(teleop_path), "sha256": file_hash(teleop_path)})
        super().__init__(node, run)
        Thread(target=self.watch_permission, daemon=True).start()

    def owns_stack_lock(self):
        try:
            pid = self.meta["pid"]
            if process_start(pid) != self.meta["supervisor_start"]:
                return False
            args = Path(f"/proc/{pid}/cmdline").read_bytes().split(b"\0")
            if not any(arg.endswith(b"/stage_a_run.py") for arg in args) or self.run.name.encode() not in args:
                return False
            held = Path(f"/proc/{pid}/fd/{self.meta['lock_fd']}").stat()
            if not os.path.samestat(held, LOCK.stat()):
                return False
            with LOCK.open("rb") as fd:
                try:
                    fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
                except BlockingIOError:
                    return True
            return False
        except OSError:
            return False

    def watch_permission(self):
        while not self.end.is_set():
            try:
                permit = read_json(self.run/"route-permit.json")
                self.permit = permit if permit["run_id"] == self.run.name else None
            except (KeyError, OSError, ValueError):
                self.permit = None
            self.end.wait(.025)

    def tick(self):
        permit = self.permit
        valid = bool(self.nav and permit and permit["uuid"] == self.nav[0]
                     and permit["valid"] is True and 0 <= monotonic()-permit["monotonic"] <= .26)
        if valid != self.enabled:
            self.enabled = valid
            self.event("phase_a_path_permission", enabled=valid, uuid=self.nav[0] if self.nav else None,
                       path_hash=permit.get("path_hash") if permit else None)
        if not valid:
            self.nav_at = 0
        super().tick()

    def command(self, data):
        op = data.get("op")
        if op == "state":
            with self.guard:
                return {**super().command(data), "topology_verified": self.topology.verified(),
                        "lease_handle_present": self.lease is not None, "armed_action": self.nav is not None}
        if op != "nav_arm":
            raise Denied("phase A does not enable manual motion endpoints")
        approved = read_json(self.run/"control/admission.json")
        if (data["uuid"] != approved["uuid"] or data["run_id"] != approved["run_id"]
                or not approved.get("plan_hash") or not 0 <= monotonic()-approved["monotonic"] <= .5):
            raise Denied("navigation requires a current confirmed plan")
        return super().command(data)


control_binding.MotionIO = MapIO
sys.modules["arbiter"] = control_binding
sys.path.insert(0, str(ARTIFACTS/"mission_ui"))
runpy.run_path(str(ARTIFACTS/"mission_ui/arbiter11.py"), run_name="__main__")

"""Run the existing snapshot adapter with a state-only Phase 1 admission surface."""
import fcntl
import os
from pathlib import Path
import runpy
import sys

from common import ART, LOCK, atomic_json, file_hash, pinned_runtime, process_start, read_json

runtime, teleop_path = pinned_runtime()
sys.path.insert(0, str(ART / "workbench_runtime"))
import control_binding
from motion import Denied


class StandbyIO(control_binding.MotionIO):
    def __init__(self, node, run):
        self.meta = read_json(run / "run_meta.json")
        atomic_json(run / "teleop-loaded.json", {"run_id": run.name, "path": str(teleop_path),
                    "sha256": file_hash(teleop_path), "arbiter_pid": os.getpid()})
        super().__init__(node, run)

    def owns_stack_lock(self):
        try:
            pid = self.meta["pid"]
            if process_start(pid) != self.meta["supervisor_start"]:
                return False
            args = Path(f"/proc/{pid}/cmdline").read_bytes().split(b"\0")
            if not any(a.endswith(b"/standby.py") for a in args) or self.run.name.encode() not in args:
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

    def command(self, data):
        if data.get("op") != "state":
            self.event("phase1_motion_denied", operation=data.get("op"))
            raise Denied("Phase 1 grants no movement authority")
        with self.guard:
            state = super().command(data)
            return {**state, "lease_handle_present": self.lease is not None,
                    "armed_action": self.nav is not None, "topology_verified": self.topology.verified()}


control_binding.MotionIO = StandbyIO
sys.modules["arbiter"] = control_binding
sys.path.insert(0, str(ART / "mission_ui"))
runpy.run_path(str(ART / "mission_ui/arbiter11.py"), run_name="__main__")

"""Expire online route permission inside the existing Nav2 velocity admission path."""
from pathlib import Path
import runpy
import sys
from threading import Thread
from time import monotonic
import json

HERE = Path(__file__).resolve().parent
ART = HERE.parent
sys.path.insert(0, str(ART / "mission_ui"))
import runtime11
import arbiter as frozen

MAX_ROUTE_AGE = 0.26


class RouteIO(frozen.MotionIO):
    def __init__(self, node, run):
        self.permission = None
        self.route_enabled = False
        super().__init__(node, run)
        Thread(target=self.watch_permission, daemon=True).start()

    def watch_permission(self):
        path = self.run / "route-permit.json"
        while not self.end.is_set():
            try:
                value = json.loads(path.read_text(encoding="utf-8"))
                self.permission = value if value["run_id"] == self.run.name else None
            except (KeyError, OSError, ValueError):
                self.permission = None
            self.end.wait(.025)

    def tick(self):
        permit = self.permission
        valid = bool(self.nav and permit and permit["uuid"] == self.nav[0]
                     and permit["valid"] is True and 0 <= monotonic()-permit["monotonic"] <= MAX_ROUTE_AGE)
        if valid != self.route_enabled:
            self.route_enabled = valid
            self.event("route_gate", enabled=valid, uuid=self.nav[0] if self.nav else None,
                       map_id=permit.get("map_id") if permit else None)
        if not valid:
            self.nav_at = 0.0
        super().tick()


frozen.MotionIO = RouteIO
runpy.run_path(str(ART / "mission_ui/arbiter11.py"), run_name="__main__")

"""Connect the R2 task overlay to the unchanged loopback mission transport."""
import runpy

from runtime12 import HERE, W10, runtime10
import mission10
from execution import execute
from planner import build
from console_state import compact, frontier_status


class ViewpointMission(mission10.MissionService):
    def execute(self, ticket, item):
        execute(self, ticket, item)

    def status(self, mid=None):
        data = super().status(mid)
        data["frontier_status"] = frontier_status()
        if mid:
            data["recovery"] = compact(data, self.ticket(mid))
        return data


mission10.MissionService = ViewpointMission
mission10.build = build
runtime10.HERE = HERE
runpy.run_path(str(W10 / "web10.py"), run_name="__main__")

"""Add read-only brake-cause evidence around the frozen Motion Arbiter."""
import json
from time import monotonic
import runpy

from runtime10 import CLOSEOUT
import motion


class DiagnosticArbiter(motion.MotionArbiter):
    def _begin_brake(self, run, stop):
        prior, live = self._lease, self._live
        if stop and prior and live and not self._brake:
            print(json.dumps({"event": "safety_brake_diagnostic", "monotonic": monotonic(),
                              "frame_age_s": monotonic() - live.at, "ready": live.ready,
                              "holds_stack_lock": live.holds_stack_lock, "peer": live.peer_has_motion,
                              "topology_verified": live.topology.verified(), "stop_latched": live.stop_latched,
                              "unexpected_goals": sorted(live.active_goals - prior.goals),
                              "lease_map": prior.map_id, "map": live.map_id}), flush=True)
        return super()._begin_brake(run, stop)


if __name__ == "__main__":
    motion.MotionArbiter = DiagnosticArbiter
    runpy.run_path(str(CLOSEOUT / "arbiter.py"), run_name="__main__")

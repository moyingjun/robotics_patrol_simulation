"""Keep the passive observer's checks and share the continuous Gazebo GT stream."""
from collections import deque
from pathlib import Path
import sys
from time import monotonic

from stop_gt import GazeboPoseTail

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / "simulation_standby"))
import observer


class StreamObserver(observer.Observer):
    def violation(self, reason):
        # Match the Phase 2 motion observer when recording commanded travel.
        if reason.startswith("nonzero_or_invalid_velocity:") or reason == "unexpected_lease_or_arm":
            return
        super().violation(reason)

    def collect_gt(self):
        # The shared stream is denser than the old single-message sampler.
        self.gt = deque(maxlen=1024)
        source = GazeboPoseTail(self.run)
        while not self.end.is_set():
            self.gt.extend(source.samples(monotonic(), observer.GT_MAX_GAP))
            self.end.wait(0.05)


if __name__ == "__main__":
    observer.Observer = StreamObserver
    observer.main()

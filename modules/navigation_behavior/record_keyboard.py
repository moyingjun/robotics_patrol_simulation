"""Reuse startup observations and record real motion without treating it as standby."""
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "simulation_standby"))
import observer


class MotionObserver(observer.Observer):
    def violation(self, reason):
        if reason.startswith("nonzero_or_invalid_velocity:") or reason == "unexpected_lease_or_arm":
            return
        super().violation(reason)


observer.Observer = MotionObserver
observer.main()

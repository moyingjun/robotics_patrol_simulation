"""Run the reviewed STOP worker with the B run's continuous Gazebo truth source."""
from pathlib import Path
import sys
from time import monotonic

from stop_gt import GazeboPoseTail

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / "w2_67_08R3_closeout"))
import stop_worker
from w266_stop_control import GT_MAX_GAP


class StreamStop(stop_worker.ContinuousStop):
    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        # RosStop starts the sampler before this subclass can replace the loop.
        self.thread.join(timeout=1.0)
        from threading import Thread
        self.thread = Thread(target=self._truth_loop, daemon=True)
        self.thread.start()

    def _truth_loop(self):
        # The inherited poll path collects GT only while the original joint
        # odometry, command, and Action cancellation checks are in force.
        source = GazeboPoseTail(self.run_dir)
        while not self.done.is_set():
            for at, pose in source.samples(monotonic(), GT_MAX_GAP):
                self.gt_queue.put((at, pose, ""))
            self.done.wait(0.05)


if __name__ == "__main__":
    stop_worker.ContinuousStop = StreamStop
    stop_worker.main()

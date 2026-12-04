"""Reuse W2.67 preflight and add the W2.68 probe and obstacle agent.

The candidate replaces only the frozen C2 preflight path (W2.67-21 already
substitutes the costmap-diagnostics probe) and starts the readiness sampler
from inside the private namespace before static transforms are published.
"""
from pathlib import Path
import signal
import subprocess
import sys

from support import ARTIFACTS, load_module

HERE = Path(__file__).resolve().parent
BASE = ARTIFACTS / 'patrol_integration/integration/host/w267_17_b_stage.py'
PROBE = HERE / 'ros_probe.py'


def start_probe(cycle):
    """Subscribe before Robot State Publisher emits the static transforms."""
    with (cycle.run / 'logs/readiness_probe.stdout').open('ab') as log:
        probe = subprocess.Popen([sys.executable, '-u', '-B', str(PROBE), str(cycle.run)],
                                 stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
    cycle.children['readiness_probe'] = probe
    cycle.record('readiness_probe_started', pid=probe.pid, read_only=True)


def main(run_id, dest):
    # The frozen stage imports shared/common from its own directory.
    sys.path.insert(0, str(BASE.parent))
    existing = load_module('w26717b_stage', BASE)
    # Reuse W2.67-21's preflight substitution unchanged.
    previous = load_module('w26721_stage', ARTIFACTS / 'camera_and_voice/host/stage.py')

    class CandidateStage(existing.StageRun):
        def start(self, name, args, **kwargs):
            return super().start(name, previous.preflight_args(
                name, list(args), existing.C2_HOST / 'c2_probe.py',
                ARTIFACTS / 'camera_and_voice/host/c2_probe_candidate.py'), **kwargs)

        def record(self, event, **fields):
            super().record(event, **fields)
            if event == 'observer_subscribed_before_stack':
                start_probe(self)
                self.wait(lambda: (self.run / 'control/w26725_ros.json').is_file(), 18,
                          'readiness subscriber did not initialize before robot spawn')
            if event == 'patrol_worker_ready':
                self.start('obstacle', [sys.executable, '-B', BASE.parent / 'w268_obstacle.py',
                                        self.run])

    existing.StageRun = CandidateStage
    return existing.main(run_id, Path(dest))


if __name__ == '__main__':
    signal.signal(signal.SIGTERM, lambda *_: signal.raise_signal(signal.SIGINT))
    raise SystemExit(main(sys.argv[1], Path(sys.argv[2])))

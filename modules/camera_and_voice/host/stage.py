"""Use the earlier stage verbatim, selecting only the candidate preflight file."""
import importlib.util
from pathlib import Path
import signal
import sys

ROOT = Path(__file__).resolve().parents[1]
BASE = ROOT.parent / 'patrol_integration/integration/host/w267_17_b_stage.py'


def preflight_args(name, args, frozen_probe, candidate_probe):
    if name != 'preflight':
        return args
    result = list(args)
    if len(result) != 4 or Path(result[2]).resolve() != frozen_probe.resolve():
        raise RuntimeError('W2.67-21: upstream preflight command changed')
    result[2] = candidate_probe
    return result


def main(run_id, dest):
    spec = importlib.util.spec_from_file_location('w26717b_candidate_stage', BASE)
    existing = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(existing)

    class CandidateStage(existing.StageRun):
        def start(self, name, args, **kwargs):
            selected = preflight_args(name, args, existing.C2_HOST / 'c2_probe.py',
                                      ROOT / 'host/c2_probe_candidate.py')
            return super().start(name, selected, **kwargs)

    existing.StageRun = CandidateStage
    return existing.main(run_id, dest)


if __name__ == '__main__':
    signal.signal(signal.SIGTERM, lambda *_: signal.raise_signal(signal.SIGINT))
    raise SystemExit(main(sys.argv[1], Path(sys.argv[2])))

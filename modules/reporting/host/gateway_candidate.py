"""W2.67-25 gateway: W2.67-22 presentation + readiness admission and route.

Control routes stay W2.67-19/17-B. The only new HTTP surface is the read-only
readiness snapshot; region patrol is added by the next workstream.
"""
import importlib.util
from pathlib import Path
import sys

from support import ARTIFACTS, load_module

ROUND = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROUND / 'host'))
from admission import Admission, ReadinessRoute  # noqa: E402
from region_patrol import RegionRoute  # noqa: E402

PREVIOUS = ARTIFACTS / 'session_launch'
sys.path.insert(0, str(PREVIOUS / 'host'))
previous = load_module('w26722_autonomy_gateway', PREVIOUS / 'host/autonomy_gateway.py')
base = previous.base
patched_backend = load_module('w267_integrated_backend', ROUND / 'host/backend.py')


class AdmissionWorkbench(Admission, patched_backend.Workbench):
    """Gate the three existing entry points; STOP, pause and release stay untouched."""


class Handler(RegionRoute, ReadinessRoute, previous.Handler):
    pass


def main(path):
    base.Workbench = AdmissionWorkbench
    previous.Handler = Handler
    previous.main(path)


if __name__ == '__main__':
    main(sys.argv[1])

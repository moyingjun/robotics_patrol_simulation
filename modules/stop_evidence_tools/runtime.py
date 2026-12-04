"""Paths to the protected R2 release and its existing motion modules."""

from pathlib import Path
import sys

HERE = Path(__file__).resolve().parent
PROJECT = HERE.parents[1]
R3 = PROJECT / "modules/stop_integration"
R2 = R3 / "candidate_8848/backend"
HANDOFFS = PROJECT / "modules"
sys.path[:0] = [str(R2 / "src"), str(R2 / "tools"), str(HANDOFFS / "stop_protocol"),
                str(HANDOFFS / "stop_probe"), str(R3)]

def socket_path(run):
    return Path(f"/tmp/w267-closeout-{run.name}") / "motion.sock"


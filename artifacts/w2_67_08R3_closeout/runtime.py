"""Paths to the protected R2 release and its existing motion modules."""

from pathlib import Path
import sys

HERE = Path(__file__).resolve().parent
PROJECT = HERE.parents[1]
R3 = PROJECT / "artifacts/w2_67_08R3"
R2 = R3 / "candidate_8848/backend"
HANDOFFS = PROJECT / "artifacts"
sys.path[:0] = [str(R2 / "src"), str(R2 / "tools"), str(HANDOFFS / "w2_67_08"),
                str(HANDOFFS / "w2_67_08R1"), str(R3)]

def socket_path(run):
    return Path(f"/tmp/w267-closeout-{run.name}") / "motion.sock"


"""Work only in the new candidate while importing protected services."""
from pathlib import Path
import os
import sys

HERE = Path(__file__).resolve().parent
PROJECT = HERE.parents[1]
W09 = HERE.parent / "control_checks"
W257 = HERE.parent / "inventory_mapping"
DATA = Path(os.environ.get("W10_ACTIVE_DATA", HERE / "runtime-data"))
MISSIONS = HERE / "missions"
PORT = 8851
sys.path.insert(0, str(W09))
from runtime09 import CLOSEOUT, R3, W260

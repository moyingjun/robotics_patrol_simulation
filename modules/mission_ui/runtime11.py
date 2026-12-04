"""Bind inherited W2.67-10 modules to an independent candidate."""
from pathlib import Path
import sys

HERE = Path(__file__).resolve().parent
W10 = HERE.parent / "mission_ui_support"
sys.path.insert(0, str(W10))
import runtime10

runtime10.HERE = HERE
runtime10.MISSIONS = HERE / "missions"
runtime10.PORT = 8852

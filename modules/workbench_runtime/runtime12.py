"""Bind the inherited mission transport to the W2.67-11 artifact."""
from pathlib import Path
import sys

HERE = Path(__file__).resolve().parent
R1 = HERE.parent / "mission_ui"
sys.path.insert(0, str(R1))
import runtime11

W10 = runtime11.W10
runtime10 = runtime11.runtime10
runtime10.HERE = HERE
runtime10.MISSIONS = HERE / "missions"
runtime10.PORT = 8861
ASSETS = {
    "/": ("index.html", "text/html; charset=utf-8"),
    "/operator.css": ("operator.css", "text/css; charset=utf-8"),
    "/operator.js": ("operator.js", "text/javascript; charset=utf-8"),
}


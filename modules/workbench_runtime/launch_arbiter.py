"""Load the candidate's handoff binding under the existing R3 snapshot adapter."""
import runpy
import sys

from runtime12 import HERE
import control_binding

sys.modules["arbiter"] = control_binding
runpy.run_path(str(HERE.parent / "mission_ui" / "arbiter11.py"), run_name="__main__")

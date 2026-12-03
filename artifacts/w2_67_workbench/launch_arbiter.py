"""Load the candidate's handoff binding under the existing R3 snapshot adapter."""
import runpy
import sys

from runtime12 import HERE
import control_binding

sys.modules["arbiter"] = control_binding
runpy.run_path(str(HERE.parent / "w2_67_10R1" / "arbiter11.py"), run_name="__main__")

"""W2.71-01 compatibility forwarding shim -> modules/patrol_integration/integration/host/legacy/c6_collector_provisional.py."""
import importlib.util as _ilu
from pathlib import Path as _Path
import sys as _sys

_CANONICAL = _Path(__file__).resolve().parents[5] / "modules/patrol_integration/integration/host/legacy/c6_collector_provisional.py"
_MOD_NAME = "_w271_canonical_patrol_c6_collector_provisional"
_MOD = _sys.modules.get(_MOD_NAME)
if _MOD is None:
    _SPEC = _ilu.spec_from_file_location(_MOD_NAME, _CANONICAL)
    _MOD = _ilu.module_from_spec(_SPEC)
    _sys.modules[_MOD_NAME] = _MOD
    _SPEC.loader.exec_module(_MOD)

globals().update({k: v for k, v in vars(_MOD).items() if not (k.startswith("__") and k.endswith("__"))})

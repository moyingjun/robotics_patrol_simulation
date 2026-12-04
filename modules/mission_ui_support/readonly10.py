"""Mount the W2.60 read-only API on candidate-owned state and evidence."""
from pathlib import Path
from types import ModuleType
import sys

from runtime10 import DATA, W260

source = W260 / "web/server_w260.py"
slot = Path(sys.argv[1]).resolve()
text = source.read_text(encoding="utf-8")
for old, new in {
    "STATE = HERE / 'state'": f"STATE = Path({str(slot)!r})",
    "RUNS = W260 / 'runs'": f"RUNS = Path({str(DATA)!r})",
}.items():
    if text.count(old) != 1:
        raise RuntimeError(f"W2.60 read-only adapter contract changed: {old}")
    text = text.replace(old, new)
module = ModuleType("w260_10_readonly")
module.__file__ = str(source)
sys.modules[module.__name__] = module
exec(compile(text, str(source), "exec"), module.__dict__)


def blocked(self):
    return self.send_error(405, "read-only W2.60 state")


module.Handler.do_POST = blocked
sys.argv[:] = [str(source), "--bind", "127.0.0.1", "--port", "8808"]
module.main()

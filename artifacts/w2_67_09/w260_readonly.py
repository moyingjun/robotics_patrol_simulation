"""Serve the original W2.60 state inside the namespace under independent state files."""
from pathlib import Path
from types import ModuleType
import sys

from runtime09 import W260

source = W260 / "web/server_w260.py"
slot = Path(sys.argv[1]).resolve()
text = source.read_text(encoding="utf-8")
old = "STATE = HERE / 'state'"
assert text.count(old) == 1
module = ModuleType("w260_09_readonly")
module.__file__ = str(source)
sys.modules[module.__name__] = module
exec(compile(text.replace(old, f"STATE = Path({str(slot)!r})"), str(source), "exec"), module.__dict__)


def blocked(self):
    return self.send_error(405, "read-only W2.60 state")


module.Handler.do_POST = blocked
sys.argv[:] = [str(source), "--bind", "127.0.0.1", "--port", "8808"]
module.main()

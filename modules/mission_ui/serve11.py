"""Start the existing isolated transport with candidate-scoped model evidence."""
import json
from pathlib import Path
import runpy
from time import monotonic_ns

from runtime11 import HERE, W10
import model10

record = model10.log


def archive_model(**row):
    response = row.pop("raw_response", None)
    record(**row)
    if response is not None:
        path = HERE / "raw" / f"model-response-{monotonic_ns()}.json"
        with path.open("x", encoding="utf-8") as stream:
            path.chmod(0o600)
            json.dump(response, stream, ensure_ascii=False, indent=2)


namespace = dict(vars(model10))
namespace["log"] = archive_model
source = (W10 / "model10.py").read_text(encoding="utf-8")
old = 'response_model=str(payload.get("model", ""))[:100])'
assert source.count(old) == 1
# Keep exact provider JSON, never the request headers or credentials.
exec(compile(source.replace(old, 'response_model=str(payload.get("model", ""))[:100], raw_response=payload)'),
             str(W10 / "model10.py"), "exec"), namespace)
namespace["log"] = archive_model
model10.interpret = namespace["interpret"]
runpy.run_path(str(W10 / "serve10.py"), run_name="__main__")

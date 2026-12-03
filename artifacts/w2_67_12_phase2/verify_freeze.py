"""Recompute the protected baseline manifests from actual bytes."""
from hashlib import file_digest
import json
from pathlib import Path
import sys


artifacts = Path(__file__).resolve().parent.parent
manifests = (("production", artifacts/"w2_67_workbench"/"BASELINE_SHA256.txt"),
             ("w2_67_11R3", artifacts/"w2_67_11R3"/"SHA256SUMS.txt"),
             ("phase1", artifacts/"w2_67_12_phase1"/"SHA256SUMS.txt"))
results = {}
for label,path in manifests:
    entries = [line.split(maxsplit=1) for line in path.read_text(encoding="utf-8-sig").splitlines() if line.strip()]
    bad = []
    for expected, name in entries:
        target = path.parent / name.lstrip("*")
        try:
            with target.open("rb") as stream:
                seen = file_digest(stream,"sha256").hexdigest()
        except OSError as exc:
            bad.append({"path":name,"error":type(exc).__name__})
            continue
        if seen != expected:
            bad.append({"path":name,"observed":seen})
    results[label] = {"matched":len(entries)-len(bad),"total":len(entries),"mismatches":bad}
print(json.dumps(results,ensure_ascii=False,indent=2))
sys.exit(any(d["mismatches"] for d in results.values()))

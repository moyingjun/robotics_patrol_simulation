"""Independently rehash the upstream manifests without modifying their files."""
import json
import sys
from hashlib import file_digest
from pathlib import Path


ARTIFACTS = Path(__file__).resolve().parents[1]
MANIFESTS = {
    "production_and_workbench_baseline": ("workbench_runtime", "BASELINE_SHA256.txt"),
    "control_validation": ("control_validation", "SHA256SUMS.txt"),
    "simulation_standby": ("simulation_standby", "SHA256SUMS.txt"),
    "navigation_behavior": ("navigation_behavior", "SHA256SUMS.txt"),
    "w2_67_13_approved_design": ("w2_67_13", "SHA256SUMS.txt"),
}


def verify(manifest):
    lines = manifest.read_text(encoding="utf-8-sig").splitlines()
    entries = [line.split(maxsplit=1) for line in lines if line.strip()]
    mismatches = []
    for expected, filename in entries:
        filename = filename.lstrip("*")
        try:
            with (manifest.parent / filename).open("rb") as stream:
                actual = file_digest(stream, "sha256").hexdigest()
        except OSError as exc:
            mismatches.append({"path": filename, "error": type(exc).__name__})
        else:
            if actual != expected:
                mismatches.append({"path": filename, "expected": expected, "actual": actual})
    return {"matched": len(entries) - len(mismatches), "total": len(entries), "mismatches": mismatches}


if __name__ == "__main__":
    result = {label: verify(ARTIFACTS / directory / name)
              for label, (directory, name) in MANIFESTS.items()}
    print(json.dumps(result, ensure_ascii=True, indent=2))
    sys.exit(any(group["mismatches"] for group in result.values()))

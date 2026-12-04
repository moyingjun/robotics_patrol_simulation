"""SHA256 manifest over the paths C4 must not modify.

    python3 tools/frozen_check.py create   # write frozen_baselines.json
    python3 tools/frozen_check.py verify   # re-hash and compare; exit 1 on drift

Only reads.  Directories whose own runs/ and evidence/ trees are historical
evidence too -- everything under them is hashed, so any in-place edit shows up
as a mismatch.
"""
from __future__ import annotations

import hashlib
import json
from pathlib import Path
import sys

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent                     # modules/w2_67_15_s2_c5/core
ART = ROOT.parents[1]                  # modules/
REPO = ART.parent
MANIFEST = ROOT / "frozen_baselines.json"

TARGETS = [
    # Production six (P0.1 frozen baseline).
    ("prod_world", REPO / "indoor_patrol/warehouse/worlds/warehouse.sdf.xacro"),
    ("prod_map_yaml", REPO / "indoor_patrol/warehouse/maps/warehouse.yaml"),
    ("prod_map_pgm", REPO / "indoor_patrol/warehouse/maps/warehouse.pgm"),
    ("prod_nav2_params", REPO / "indoor_patrol/warehouse/config/nav2_params.yaml"),
    ("prod_robot_sdf", REPO / "indoor_patrol/warehouse/robot/gz_waffle_rgb.sdf.xacro"),
    ("prod_robot_urdf", REPO / "indoor_patrol/warehouse/robot/turtlebot3_waffle.urdf"),
]

# Frozen trees that ship their own SHA256 manifest; verifying theirs is the
# stronger proof (it was written by the run that produced them, not by C4).
SELF_MANIFESTED = [
    ("w2_67_15_s2_c4", ART / "w2_67_15_s2_c4", "SHA256SUMS"),
    ("station_observation", ART / "station_observation", "SHA256SUMS"),
    ("navigation_preview", ART / "navigation_preview", "SHA256SUMS.txt"),
    ("stop_evidence_tools", ART / "stop_evidence_tools", "SHA256SUMS.txt"),
    ("navigation_operator", ART / "navigation_operator", "SHA256SUMS"),
]

SKIP_PARTS = {"__pycache__", ".pytest_cache"}


def digest(path: Path) -> str:
    h = hashlib.sha256()
    with path.open("rb") as stream:
        for chunk in iter(lambda: stream.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def walk(label, base):
    rows = {}
    if not base.exists():
        return {f"{label}:MISSING": None}
    if base.is_file():
        rows[f"{label}"] = digest(base)
        return rows
    for path in sorted(base.rglob("*")):
        if path.is_dir() or any(part in SKIP_PARTS for part in path.parts):
            continue
        rel = f"{label}/{path.relative_to(base).as_posix()}"
        rows[rel] = digest(path)
    return rows


def build():
    rows = {}
    for label, base in TARGETS:
        rows.update(walk(label, base))
    return rows


def verify_self_manifested():
    """Re-hash exactly the files a frozen tree's own manifest lists.

    The manifest paths are relative to the tree root, as sha256sum wrote them
    (``./x`` or ``x``; the C2 one uses binary-mode asterisks).
    """
    report = []
    for label, base, manifest_name in SELF_MANIFESTED:
        manifest = base / manifest_name
        if not manifest.is_file():
            report.append({"tree": label, "error": "manifest missing"})
            continue
        listed = bad = 0
        missing = []
        for line in manifest.read_text(encoding="utf-8", errors="replace").splitlines():
            line = line.strip()
            if not line:
                continue
            # sha256sum writes "<hash>  <name>" (binary mode prefixes the name
            # with "*"); the C2 manifest used a single space, so split on the
            # first whitespace run instead of a fixed two-space separator.
            parts = line.split(None, 1)
            if len(parts) != 2:
                continue
            expected, name = parts[0], parts[1].lstrip("*").strip()
            if not expected or not name:
                continue
            listed += 1
            path = base / name
            if not path.is_file():
                missing.append(name)
                continue
            if digest(path) != expected:
                bad += 1
        report.append({"tree": label, "manifest": manifest_name, "listed": listed,
                       "mismatched": bad, "missing": len(missing),
                       "missing_sample": missing[:5]})
    ok = all(not row.get("error") and not row.get("mismatched") and not row.get("missing")
             for row in report)
    print(json.dumps({"schema": "w26715.s2.c5.frozen.1", "self_manifested": report,
                      "ok": ok}, ensure_ascii=False, indent=1))
    return 0 if ok else 1


def main(argv):
    mode = argv[1] if len(argv) > 1 else "verify"
    if mode == "self":
        return verify_self_manifested()
    if mode not in ("verify", "create"):
        print("usage: frozen_check.py [create|verify|self]", file=sys.stderr)
        return 2
    rows = build()
    missing = [key for key, value in rows.items() if value is None]
    if mode == "create":
        MANIFEST.write_text(json.dumps({"schema": "w26715.s2.c5.frozen.1",
                                        "files": rows}, ensure_ascii=False,
                                       indent=1, sort_keys=True) + "\n",
                            encoding="utf-8")
        print(json.dumps({"written": str(MANIFEST), "files": len(rows),
                          "missing": missing}, ensure_ascii=False))
        return 0 if not missing else 1
    if not MANIFEST.is_file():
        print("manifest missing; run create first", file=sys.stderr)
        return 2
    pinned = json.loads(MANIFEST.read_text(encoding="utf-8"))["files"]
    drift = []
    for key, value in pinned.items():
        now = rows.get(key)
        if now != value:
            drift.append({"path": key, "pinned": value, "now": now})
    added = sorted(key for key in rows if key not in pinned)
    report = {"schema": "w26715.s2.c5.frozen.1",
              "checked": len(pinned), "drift": drift, "added": added,
              "missing_now": missing}
    print(json.dumps(report, ensure_ascii=False, indent=1))
    return 0 if not drift and not added else 1


if __name__ == "__main__":
    raise SystemExit(main(sys.argv))

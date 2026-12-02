#!/usr/bin/env python3
"""Write the W2.66 A1 read-only asset SHA256 manifest.

This tool only reads protected assets and writes the manifest to a caller-named
path (normally ``evidence/A1/asset_sha256.json``).  It never edits production
or W2.57 files.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import os
import sys
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, Sequence

ROOT = Path(__file__).resolve().parents[1]
ARTIFACTS = ROOT.parent
WORKSPACE = ARTIFACTS.parent
CONFIG_PATH = ROOT / "config" / "w266_asset_baseline.json"
DEFAULT_OUTPUT = ROOT / "evidence" / "A1" / "asset_sha256.json"


def sha256_file(path: Path) -> str:
    digest = hashlib.sha256()
    with open(path, "rb") as handle:
        for chunk in iter(lambda: handle.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def check_file(path: Path, expected: str | None, source: str) -> dict[str, Any]:
    exists = path.is_file()
    actual = sha256_file(path) if exists else None
    if not exists:
        status = "MISSING"
    elif expected is None:
        status = "RECORDED"
    elif actual == expected:
        status = "OK"
    else:
        status = "DRIFT"
    mtime = path.stat().st_mtime if exists else None
    return {
        "path": str(path),
        "relative": os.path.relpath(path, WORKSPACE).replace("\\", "/"),
        "source": source,
        "expected_sha256": expected,
        "actual_sha256": actual,
        "status": status,
        "mtime_epoch": mtime,
        "mtime_utc": (
            datetime.fromtimestamp(mtime, timezone.utc).isoformat()
            if mtime is not None
            else None
        ),
    }


def build_manifest() -> dict[str, Any]:
    config = json.loads(CONFIG_PATH.read_text(encoding="utf-8"))
    baseline_path = WORKSPACE / config["production_baseline"]
    if not baseline_path.is_file():
        raise FileNotFoundError(baseline_path)
    baseline = json.loads(baseline_path.read_text(encoding="utf-8"))

    source_path = WORKSPACE / str(baseline["source"]).replace("\\", "/")
    source_check = check_file(source_path, baseline["source_sha256"], "p0_1_source")

    production = [
        check_file(
            WORKSPACE / relative,
            entry["sha256"],
            f"p0_1_baseline:{entry['id']}",
        )
        for relative, entry in sorted(baseline["files"].items())
    ]

    w257_root = WORKSPACE / config["w257_root"]
    w257 = [
        check_file(w257_root / relative, expected, "w2_57_reported")
        for relative, expected in sorted(config["w257"].items())
    ]

    readonly: list[dict[str, Any]] = []
    for group, spec in sorted(config.get("readonly_sources", {}).items()):
        root = (WORKSPACE / spec["root"]).resolve()
        for relative, expected in sorted(spec["files"].items()):
            readonly.append(
                check_file(root / relative, expected, f"a1_snapshot:{group}")
            )

    files = [source_check] + production + w257 + readonly
    bad = [item for item in files if item["status"] in ("MISSING", "DRIFT")]
    cutoff = datetime.fromisoformat(config["a1_started_utc"])
    modified_after_a1 = [
        item
        for item in files
        if item["mtime_epoch"] is not None and item["mtime_epoch"] > cutoff.timestamp()
    ]
    return {
        "schema": "w266-asset-manifest/1",
        "generated_utc": datetime.now(timezone.utc).isoformat(),
        "workspace": str(WORKSPACE),
        "config": str(CONFIG_PATH),
        "config_sha256": sha256_file(CONFIG_PATH),
        "production_baseline": str(baseline_path),
        "production_baseline_sha256": sha256_file(baseline_path),
        "source_baseline": {
            "path": str(source_path),
            "expected_sha256": baseline["source_sha256"],
            "status": source_check["status"],
        },
        "a1_started_utc": config["a1_started_utc"],
        "files": files,
        "ok": not bad and not modified_after_a1,
        "bad": [
            {"relative": item["relative"], "status": item["status"]}
            for item in bad
        ],
        "modified_after_a1_start": [
            {"relative": item["relative"], "mtime_utc": item["mtime_utc"]}
            for item in modified_after_a1
        ],
    }


def main(argv: Sequence[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", default=str(DEFAULT_OUTPUT))
    args = parser.parse_args(argv)
    manifest = build_manifest()
    output = Path(args.output)
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_text(
        json.dumps(manifest, indent=2, ensure_ascii=False) + "\n",
        encoding="utf-8",
    )
    print(
        json.dumps(
            {
                "ok": manifest["ok"],
                "output": str(output),
                "checked": len(manifest["files"]),
                "bad": manifest["bad"],
            },
            indent=2,
            ensure_ascii=False,
        )
    )
    return 0 if manifest["ok"] else 1


if __name__ == "__main__":
    sys.exit(main())

#!/usr/bin/env python3
"""Regenerate the W2.66 SHA256SUMS manifest.

Only deliverables, documents and compact evidence are included; ``runs/**``
and large runtime logs are intentionally excluded (the acceptance matrix
allows hashing large run files separately).  The file itself is excluded.
"""

from __future__ import annotations

import argparse
import hashlib
import sys
from pathlib import Path
from typing import Sequence

ROOT = Path(__file__).resolve().parents[1]

INCLUDE_DIRS = ("config", "src", "tests", "tools", "web", "ready")
INCLUDE_EVIDENCE = ("A1", "A2", "A3", "A3_2")
INCLUDE_TOP = ("*.md",)


def sha256_file(path: Path) -> str:
    digest = hashlib.sha256()
    with open(path, "rb") as handle:
        for chunk in iter(lambda: handle.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def files(include_a4: bool = False) -> list[Path]:
    found: set[Path] = set()
    for dirname in INCLUDE_DIRS:
        base = ROOT / dirname
        if not base.is_dir():
            continue
        for path in base.rglob("*"):
            if path.is_file() and "__pycache__" not in path.parts:
                found.add(path)
    for pattern in INCLUDE_TOP:
        for path in ROOT.glob(pattern):
            if path.is_file() and path.name != "SHA256SUMS":
                found.add(path)
    stages = INCLUDE_EVIDENCE + (("A4",) if include_a4 else ())
    for stage in stages:
        base = ROOT / "evidence" / stage
        if not base.is_dir():
            continue
        for path in base.rglob("*"):
            if path.is_file() and path.suffix.lower() in {".json", ".log", ".txt", ".md", ".csv"}:
                found.add(path)
    return sorted(found, key=lambda item: item.relative_to(ROOT).as_posix())


def main(argv: Sequence[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", default=str(ROOT / "SHA256SUMS"))
    parser.add_argument("--include-a4", action="store_true")
    args = parser.parse_args(argv)
    lines = []
    for path in files(include_a4=args.include_a4):
        relative = path.relative_to(ROOT).as_posix()
        lines.append(f"{sha256_file(path)} *{relative}")
    target = Path(args.out)
    target.write_text("\n".join(lines) + "\n", encoding="utf-8")
    print(f"{len(lines)} files -> {target}")
    return 0


if __name__ == "__main__":
    sys.exit(main())

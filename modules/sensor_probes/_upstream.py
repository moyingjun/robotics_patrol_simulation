"""Pinned upstream loader for the W2.67-15-P2 candidate.

This candidate owns **no copy** of upstream logic.  Everything geometric,
canonical or sampling-related is loaded read-only, by absolute path, from:

* ``w2_67_15_p1_candidate/taskplan/{geometry,selection,canonical,diagnostics}.py``
      — the frozen TaskPlan offline kernel (polygon topology, w213b sampling,
        canonical JSON, diagnostics).  These are loaded by the geometry
        candidate's own ``reused.py``, which pins their SHA-256; those pins are
        inherited unmodified.
* ``map_and_control_ui/src/w266_map_contract.py``
      — the single coordinate/classification contract (MapInfo, yaw-aware
        transforms, occupancy classes, PGM + map_server YAML parsing).  Pinned
        by the geometry candidate's ``reused.py``; inherited.
* ``w2_67_15_geometry_candidate/{reused.py,region_geometry.py}``
      — the audited region-geometry layer (quantise -> rasterise -> clip ->
        membership -> observation stations -> w213b sampling delegate).  Pinned
        HERE, by this file.

Rules:

* Nothing upstream is ever written to.  A byte drift between the pinned hash
  and the file on disk fails the import — a silently changed kernel would make
  every test vector and digest in this candidate meaningless.  Set
  ``ALLOW_DRIFT=1`` only for exploration; the report then refuses pinned
  baseline claims.
* The geometry candidate's ``reused`` module must be registered under the
  exact name ``reused`` in ``sys.modules`` because ``region_geometry.py``
  imports ``from reused import ...``.  Its import-time side effect is the
  pinned bootstrap of the P1 leaves and the w266 contract — that IS the
  inheritance chain, executed once.
"""

from __future__ import annotations

import hashlib
import importlib.util
import os
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
ARTIFACTS = ROOT / "modules"

GEOMETRY_DIR = ARTIFACTS / "w2_67_15_geometry_candidate"

GEOMETRY_FILES = {
    "reused": GEOMETRY_DIR / "reused.py",
    "region_geometry": GEOMETRY_DIR / "region_geometry.py",
}
GEOMETRY_PINS = {
    "reused": "e4ff830970bda2bd999591ad1317b19c9a8a689e59c85afd24c60c2ed8919672",
    "region_geometry": "204f66b1689ee5f994835f660bb265f48855959b71dbf9e518a7b414e4a5af48",
}

ALLOW_DRIFT = os.environ.get("ALLOW_DRIFT") == "1"
DRIFT: list[str] = []


class UpstreamError(RuntimeError):
    """An upstream module is missing or its bytes drifted from the pinned hash."""


def _sha256(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def _load(name: str, path: Path, digest: str | None = None):
    if not path.is_file():
        raise UpstreamError(
            f"upstream module not found: {path}\n"
            "This candidate must not reimplement upstream logic; restore the "
            "pinned upstream file or set ALLOW_DRIFT=1 only for exploration.")
    if digest is not None:
        actual = _sha256(path)
        if actual != digest:
            message = f"{path} sha256 {actual} != pinned {digest}"
            if not ALLOW_DRIFT:
                raise UpstreamError(message + " (set ALLOW_DRIFT=1 to explore anyway)")
            DRIFT.append(message)
    spec = importlib.util.spec_from_file_location(name, path)
    if spec is None or spec.loader is None:
        raise UpstreamError(f"cannot create an import spec for {path}")
    module = importlib.util.module_from_spec(spec)
    sys.modules[name] = module           # required: dataclasses resolve their module
    spec.loader.exec_module(module)
    return module


# The geometry candidate's reused.py must live under the exact name "reused":
# region_geometry.py does ``from reused import ...``.  Loading it also
# bootstraps the pinned P1 leaf modules and the w266 map contract.
_load("reused", GEOMETRY_FILES["reused"], GEOMETRY_PINS["reused"])
region_geometry = _load("region_geometry", GEOMETRY_FILES["region_geometry"],
                        GEOMETRY_PINS["region_geometry"])

PINS = {
    "w2_67_15_geometry_candidate/reused.py": GEOMETRY_PINS["reused"],
    "w2_67_15_geometry_candidate/region_geometry.py": GEOMETRY_PINS["region_geometry"],
    # Inherited pins, enforced at geometry-candidate import time and echoed here
    # for the provenance record.
    "w2_67_15_p1_candidate/taskplan/geometry.py":
        "91b85be21845729e65575abdc8117038a8948d72a9dbdaace6031801e3406742",
    "w2_67_15_p1_candidate/taskplan/selection.py":
        "83b47c792f0e00ecb63f6194489e33469f46c34af880cefc08446be5dccf44d7",
    "w2_67_15_p1_candidate/taskplan/canonical.py":
        "e8b3af8916da30ac6c831be52f05078b7e722154305d0e9234fa3663e9ae149e",
    "w2_67_15_p1_candidate/taskplan/diagnostics.py":
        "4869ad5caa04ed72d410f9a46c829f1474202d710498679a87c5a9507cdb6baa",
    "map_and_control_ui/src/w266_map_contract.py":
        "bba8e2d218526dbb0a26ab9c1719f6d3f1a7aa5c0e2f0925c5f1035a82778fc7",
}


def provenance() -> dict:
    """Machine-readable reuse record for the report and the result document."""
    reused_module = sys.modules["reused"]
    return {
        "reuse_mode": "absolute-path module load of pinned upstream files",
        "taskplan_package_imported": False,
        "region_geometry_version": "w26715.geometry.1.0.0",
        "pins": dict(sorted(PINS.items())),
        "files": {name: path.relative_to(ROOT).as_posix()
                  for name, path in GEOMETRY_FILES.items()},
        "drift_allowed": ALLOW_DRIFT,
        "drift": list(DRIFT),
        "inherited_pins_enforced_by": reused_module.__file__.replace("\\", "/"),
    }

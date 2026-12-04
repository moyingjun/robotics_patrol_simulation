"""Read-only formal-scene projection for the offline preview workbench.

This helper reuses ``integration/host/context.py`` (``Catalog`` and
``build_context``) together with the archived W16 ``map.json`` so the formal
preview can show the frozen 4-station / 4-rack / 16-slot SCN-A scene on the
real SLAM occupancy grid.

Design rules:

* Importing this module performs no file creation, no file modification and
  does not start any thread or child process.  The host module is imported
  lazily, only when a scene object is actually requested.
* The map grid, origin, size, HOME and catalog all come from the same frozen
  inputs; nothing is re-derived from a live ROS or Nav2 session.
* The initial observation ledger is deliberately empty: every one of the 16
  slots starts ``UNKNOWN`` / ``NOT_OBSERVED``.  No ``object_id`` or ``sku_id``
  is copied out of the scene bin catalog, because the scene catalog describes
  what *should* be there, not what a camera actually observed.
"""

from __future__ import annotations

import importlib.util
import json
import sys
from pathlib import Path

SCENE_FORMAL = "formal"
SCENE_SAMPLE = "sample"

ROUND = Path(__file__).resolve().parents[1]
ARTIFACTS = ROUND.parent
HOST_CONTEXT_PATH = ROUND / "integration/host/context.py"
ARCHIVED_MAP_PATH = (
    ARTIFACTS
    / "ros_telemetry/integration/runs/w267s216_20261130T121545_f3b57e3e/map.json"
)

FORMAL_STATION_IDS = ("obs_A1", "obs_A2", "obs_B1", "obs_B2")
FORMAL_RACK_IDS = ("A1", "A2", "B1", "B2")
FORMAL_SLOT_COUNT = 16

_HOST_MODULE_NAME = "w26717b_formal_host_context"


def _host_module():
    """Load ``integration/host/context.py`` once, under a private name."""

    module = sys.modules.get(_HOST_MODULE_NAME)
    if module is not None:
        return module
    spec = importlib.util.spec_from_file_location(_HOST_MODULE_NAME, HOST_CONTEXT_PATH)
    if spec is None or spec.loader is None:
        raise RuntimeError("host context module is unavailable")
    module = importlib.util.module_from_spec(spec)
    sys.modules[_HOST_MODULE_NAME] = module
    spec.loader.exec_module(module)
    return module


class FormalCatalog:
    """TaskWorkflow-facing view over the host ``Catalog``.

    ``TaskWorkflow._clean_goals`` reads ``catalog.scene["racks"]`` expecting an
    ``id`` key, while the frozen ``scene_resolved.json`` uses ``rack_id``.  This
    thin adapter exposes the host catalog without copying it, adding only the
    rack-shaped view the workflow expects.
    """

    def __init__(self, catalog=None):
        self._catalog = catalog if catalog is not None else _host_module().Catalog()
        self.stations = self._catalog.stations
        self.slot_scene = self._catalog.slot_scene
        self.slot_bin = self._catalog.slot_bin
        self.slot_placard = self._catalog.slot_placard
        self.scene = {
            "scene_name": self._catalog.scene.get("scene_name"),
            "racks": [
                {"id": row.get("rack_id"), **row}
                for row in (self._catalog.scene.get("racks") or [])
                if isinstance(row, dict)
            ],
        }

    @property
    def catalog(self):
        return self._catalog

    def station_for_slot(self, slot_id):
        return self._catalog.station_for_slot(slot_id)

    def slot_meta(self, slot_id):
        return self._catalog.slot_meta(slot_id)

    def home_pose(self):
        return self._catalog.home_pose()

    def build_context(self, map_document, digest):
        return self._catalog.build_context(map_document, digest)


def formal_catalog(catalog=None):
    """Return the formal-scene catalog adapter (4 stations, 16 slots)."""

    return FormalCatalog(catalog)


def load_archived_map(path=None):
    """Load the frozen W16 SLAM ``map.json`` (read-only)."""

    source = Path(path) if path is not None else ARCHIVED_MAP_PATH
    return json.loads(source.read_text(encoding="utf-8"))


def map_digest(map_document):
    """Occupancy digest using the host ``occupancy_digest`` rule."""

    return _host_module().occupancy_digest(map_document)


def build_formal_context(catalog=None, map_document=None):
    """Build the formal context from the host Catalog and archived map.

    The context is relabelled as an offline MOCK view: it must never claim a
    LIVE map or a Nav2-derived route.
    """

    active_catalog = catalog if catalog is not None else formal_catalog()
    document = map_document if map_document is not None else load_archived_map()
    digest = map_digest(document)
    context = active_catalog.build_context(document, digest)
    context["evidence_level"] = "MOCK"
    context["run_id"] = ""
    context["scene"] = SCENE_FORMAL
    context["offline"] = True
    context["source"] = "MOCK"
    ui = dict(context.get("ui") or {})
    ui["source"] = "MOCK 正式场景离线预览（未连接 ROS / Gazebo / Nav2）"
    ui["scene"] = SCENE_FORMAL
    ui["map_version"] = document.get("version")
    ui["map_datum_m"] = list(document.get("datum") or [0.0, 0.0, 0.0])
    ui["note"] = "只读 W16 归档 map.json 与 W2.57 目录；合成路线为 MOCK，非 Nav2 结果。"
    context["ui"] = ui
    return context


def initial_ledger(context=None):
    """Return the all-UNKNOWN starting ledger for the formal scene.

    Intentionally contains no observed identity: ``object_id`` is ``None``,
    ``sku_id`` is empty and ``stations`` is empty for every slot.
    """

    active_context = context if context is not None else build_formal_context()
    slots = []
    for row in active_context.get("slots") or []:
        slot_id = row.get("slot_id")
        if not slot_id:
            continue
        slots.append({
            "slot_id": slot_id,
            "rack_id": row.get("rack_id"),
            "state": "UNKNOWN",
            "object_id": None,
            "sku_id": "",
            "marker_id": None,
            "stations": [],
            "observation_source": "NOT_OBSERVED",
            "unknown_reason": "NOT_OBSERVED",
            "last_decidable_sim": None,
            "evidence": {"frames_decidable": 0},
        })
    total = len(slots)
    return {
        "schema": "w26717.observed_inventory.v1",
        "source": "MOCK",
        "scene": SCENE_FORMAL,
        # No observation run exists in offline formal mode; never reuse an
        # older run's identity or results.
        "run_id": "",
        "task_id": None,
        "mode": "FORMAL_PREVIEW",
        "generated_at": None,
        "counts": {"OCCUPIED": 0, "EMPTY": 0, "UNKNOWN": total},
        "anomalies": [],
        "anomaly_counts": {},
        "identities": [],
        "coverage": {"target_slots": total, "observed_slots": 0,
                     "decided_slots": 0, "unknown_slots": total},
        "slots": slots,
    }


__all__ = [
    "SCENE_FORMAL",
    "SCENE_SAMPLE",
    "ARCHIVED_MAP_PATH",
    "FORMAL_STATION_IDS",
    "FORMAL_RACK_IDS",
    "FORMAL_SLOT_COUNT",
    "FormalCatalog",
    "formal_catalog",
    "load_archived_map",
    "map_digest",
    "build_formal_context",
    "initial_ledger",
]

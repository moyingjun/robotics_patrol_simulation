"""Constrain AI inventory resolution and handoff to one verified inspection run."""

from copy import deepcopy
import re

from motion import Denied


def normalize_instruction(text):
    """Normalize the UI's supported nearest-first and HOME phrasings."""
    text = re.sub(r"优先(?:检查|巡检)?距离当前位置最近的(?:货位|目标)", "从近到远", text)
    return re.sub(r"(?:(?:完成后|最后|然后)\s*)?回到\s*(HOME|基地|起点)", r"返回\1", text, flags=re.I)


def resolve_live_task(warehouse, task, live_state, run):
    if (run.port != 8808 or live_state.get("source") != "LIVE"
            or live_state.get("run", {}).get("active") is not True
            or live_state["run"].get("id") != run.run_id):
        raise Denied("inventory must come from the active 8808 inspection run")
    inventory = live_state.get("inventory") or {}
    rows = inventory.get("slots")
    if inventory.get("run_id") != run.run_id or inventory.get("scenario") != "SCN-A" or not isinstance(rows, list):
        raise Denied("no same-run SCN-A inventory")
    if any(not isinstance(row, dict) or not isinstance(row.get("slot_id"), str) for row in rows):
        raise Denied("invalid live inventory")
    observed = {row["slot_id"]: row for row in rows}
    if len(observed) != len(rows) or set(observed) != {row["slot_id"] for row in warehouse.slots}:
        raise Denied("inventory does not cover the formal slot catalog")
    if (not isinstance(task, dict) or not isinstance(task.get("targets"), list)
            or not 1 <= len(task["targets"]) <= len(observed)):
        raise Denied("invalid structured task")
    selected = {}
    for target in task["targets"]:
        if not isinstance(target, dict) or not target:
            raise Denied("invalid task target")
        filters = {key: value for key, value in target.items() if key != "sku"}
        sku = target.get("sku")
        if "sku" in target and (not isinstance(sku, str) or sku not in warehouse.sku_names):
            raise Denied("unknown SKU")
        selectors = [filters] if filters else [{"slot_id": slot} for slot in observed]
        subset = warehouse.resolve({**task, "targets": selectors})
        count = 0
        for slot in subset["slots"]:
            actual = observed[slot["slot_id"]]
            if sku and (actual.get("state") != "occupied" or actual.get("sku_id") != sku):
                continue
            count += 1
            selected[slot["slot_id"]] = {
                "slot_id": slot["slot_id"], "station": slot["station"], "state": actual.get("state"),
                "sku_id": actual.get("sku_id"), "unknown_reason": actual.get("unknown_reason"),
            }
        if not count:
            raise Denied("this target has no matching observation in the active inventory")
    stations = {slot["station"] for slot in selected.values()}
    return {"run_id": run.run_id, "source": "LIVE", "generated_at": inventory.get("generated_at"),
            "slots": list(selected.values()),
            "stations": [s["name"] for s in warehouse.route["stations"] if s["name"] in stations],
            "task": deepcopy(task)}


def patrol_route(template, resolved, order, *, run, map_id, planner_run, planner_map_id):
    """Create the route consumed by W260_ROUTE when the planner is on this same stack."""
    if (run.port != 8808 or resolved.get("source") != "LIVE" or resolved.get("run_id") != run.run_id
            or planner_run != run or not map_id or planner_map_id != map_id):
        raise Denied("costed route and observed inventory must share the patrol run and map")
    if resolved.get("task", {}).get("return_home") is not True:
        raise Denied("this W2.60 task handoff requires a HOME leg")
    stations = {s["name"]: s for s in template["stations"]}
    if (not isinstance(order, (list, tuple)) or len(order) < 2 or order[-1] != "HOME"
            or len(order) != len(set(order)) or set(order[:-1]) != set(resolved["stations"])
            or not set(order[:-1]) <= stations.keys()):
        raise Denied("validated plan must visit each requested station and finish at HOME")
    materialized = deepcopy(template)
    materialized["description"] = " → ".join(order)
    materialized["stations"] = [deepcopy(stations[name]) for name in order[:-1]]
    return materialized

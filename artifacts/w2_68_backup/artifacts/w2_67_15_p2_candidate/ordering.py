"""P2-C: route ordering over the directed cost matrix.

The solver keeps the P1 kernel's two regimes — exact subset DP for small
station sets (the same ``(visited, last)`` state shape as
``taskplan.selection._optimize``) and deterministic greedy insertion above the
DP bound — but every transition cost comes from the injected directed matrix
instead of a Euclidean assumption.

Regime rules:

* ``FIXED`` — the caller declares the order.  Legs are evaluated honestly and
  may be non-OK: the order is the caller's decision, the costs are the data's
  truth, and the route is confirmable only when every leg is OK.
* ``OPTIMIZE`` — the solver may only emit an order that is a *complete chain
  of OK edges* (start anchor -> stations -> end anchor).  If no such chain
  exists, it emits nothing and reports the unavailable edges; inventing an
  order over missing costs would be a fabricated route.
* Precedence constraints reuse the P1 dependency/topological-check pattern.
* All tie-breaks are (cost, stable id) so identical inputs give identical
  orders.
"""

from __future__ import annotations

from functools import lru_cache
from typing import Mapping, Sequence

from _upstream import region_geometry as rg
from costing import CostMatrix, OK
from diagnostics import PlanError

DP_STATION_LIMIT = 8          # same bound the P1 kernel uses for exact DP
METHOD_FIXED = "FIXED"
METHOD_EXACT_DP = "EXACT_DP"
METHOD_GREEDY = "GREEDY"


def _leg(matrix: CostMatrix, from_id: str, to_id: str, index: int) -> dict:
    edge = matrix.get(from_id, to_id)
    leg = {"index": index, "from": from_id, "to": to_id, "status": edge.status}
    if edge.status == OK:
        leg["cost_mm"] = edge.cost_mm
        leg["basis"] = edge.basis
    return leg


def _checked_precedence(station_ids, precedence) -> dict:
    """Dependencies per station (P1 pattern: unknown ids and cycles are errors)."""
    dependencies = {station_id: set() for station_id in station_ids}
    for index, pair in enumerate(precedence):
        if not isinstance(pair, (list, tuple)) or len(pair) != 2:
            raise PlanError("PRECEDENCE_SHAPE",
                            "each precedence entry must be [before, after]",
                            f"/visit/precedence/{index}")
        for position, station_id in enumerate(pair):
            if station_id not in dependencies:
                raise PlanError("UNKNOWN_VISIT_ID",
                                f"precedence names unknown station {station_id!r}",
                                f"/visit/precedence/{index}/{position}")
        dependencies[pair[1]].add(pair[0])
    visited = set()
    while len(visited) < len(dependencies):
        available = {item for item in dependencies.keys() - visited
                     if dependencies[item] <= visited}
        if not available:
            raise PlanError("PRECEDENCE_CYCLE", "precedence contains a cycle", "/visit/precedence")
        visited.update(available)
    return dependencies


def _fixed_order(matrix: CostMatrix, station_ids, fixed_order, precedence,
                 start_id: str, end_id: str | None) -> dict:
    dependencies = _checked_precedence(station_ids, precedence)
    issues = []
    for index, station_id in enumerate(fixed_order):
        if station_id not in dependencies:
            issues.append((f"/visit/fixed_order/{index}", "UNKNOWN_VISIT_ID",
                           f"unknown station {station_id!r}"))
    omitted = sorted(set(station_ids) - set(fixed_order))
    duplicated = sorted({item for item in fixed_order if fixed_order.count(item) > 1})
    if omitted:
        issues.append(("/visit/fixed_order", "INCOMPLETE_FIXED_ORDER",
                       "missing stations: " + ", ".join(omitted)))
    if duplicated:
        issues.append(("/visit/fixed_order", "INCOMPLETE_FIXED_ORDER",
                       "repeated stations: " + ", ".join(duplicated)))
    if issues:
        field, code, message = issues[0]
        raise PlanError(code, message, field)

    visited = set()
    chain = [start_id]
    for index, station_id in enumerate(fixed_order):
        if dependencies[station_id] - visited:
            raise PlanError("FIXED_ORDER_CONFLICT",
                            f"fixed order violates precedence for {station_id!r}",
                            f"/visit/fixed_order/{index}")
        chain.append(station_id)
        visited.add(station_id)
    if end_id is not None:
        chain.append(end_id)

    legs = [_leg(matrix, chain[i], chain[i + 1], i) for i in range(len(chain) - 1)]
    blocking = [leg for leg in legs if leg["status"] != OK]
    return {
        "method": METHOD_FIXED,
        "order": chain,
        "legs": legs,
        "total_cost_mm": sum(leg["cost_mm"] for leg in legs) if not blocking else None,
        "route_status": "SOLVED" if not blocking else "UNRESOLVED",
        "unavailable_edges": [f"{leg['from']}>{leg['to']}" for leg in blocking],
    }


def _exact_dp(matrix: CostMatrix, station_ids, dependencies,
              start_id: str, end_id: str | None) -> dict | None:
    """Subset DP over OK transitions only; ``None`` when no complete chain exists."""
    ordered_ids = sorted(station_ids)
    index_of = {station_id: index for index, station_id in enumerate(ordered_ids)}
    size = len(ordered_ids)
    all_visited = (1 << size) - 1

    def ok_cost(a, b):
        return matrix.ok_cost(a, b)

    @lru_cache(maxsize=None)
    def best(visited: int, last_index: int) -> tuple[int, tuple] | None:
        last_id = ordered_ids[last_index] if visited else start_id
        remaining = [i for i in range(size)
                     if not (visited >> i) & 1
                     and dependencies[ordered_ids[i]] <=
                     {ordered_ids[j] for j in range(size) if (visited >> j) & 1}]
        if not remaining:
            if end_id is None:
                return 0, ()
            closing = ok_cost(last_id, end_id)
            if closing is None:
                return None
            return closing, ()
        options = []
        for next_index in remaining:
            step = ok_cost(last_id, ordered_ids[next_index])
            if step is None:
                continue
            tail = best(visited | (1 << next_index), next_index)
            if tail is None:
                continue
            options.append((step + tail[0], (next_index, *tail[1])))
        if not options:
            return None
        return min(options, key=lambda item: (item[0], item[1]))

    solution = best(0, size) if size else None
    if size == 0:
        if end_id is None:
            return {"method": METHOD_EXACT_DP, "order": [start_id], "legs": [],
                    "total_cost_mm": 0, "route_status": "SOLVED", "unavailable_edges": []}
        closing = ok_cost(start_id, end_id)
        if closing is None:
            return None
        return {"method": METHOD_EXACT_DP, "order": [start_id, end_id],
                "legs": [_leg(matrix, start_id, end_id, 0)],
                "total_cost_mm": closing, "route_status": "SOLVED", "unavailable_edges": []}
    if solution is None:
        return None
    _, order = solution
    chain = [start_id] + [ordered_ids[i] for i in order] + ([end_id] if end_id else [])
    legs = [_leg(matrix, chain[i], chain[i + 1], i) for i in range(len(chain) - 1)]
    return {"method": METHOD_EXACT_DP, "order": chain, "legs": legs,
            "total_cost_mm": sum(leg["cost_mm"] for leg in legs),
            "route_status": "SOLVED", "unavailable_edges": []}


def _greedy(matrix: CostMatrix, station_ids, dependencies,
            start_id: str, end_id: str | None) -> dict | None:
    """Deterministic nearest-by-cost walk; ``None`` when it gets stuck."""
    remaining = set(station_ids)
    chain = [start_id]
    visited = set()
    legs = []
    current = start_id
    while remaining:
        available = [item for item in remaining if dependencies[item] <= visited]
        reachable = [(matrix.ok_cost(current, item), item) for item in available]
        reachable = [(cost, item) for cost, item in reachable if cost is not None]
        if not reachable:
            return None
        cost, next_id = min(reachable, key=lambda item: (item[0], item[1]))
        legs.append(_leg(matrix, current, next_id, len(legs)))
        chain.append(next_id)
        visited.add(next_id)
        remaining.remove(next_id)
        current = next_id
    if end_id is not None:
        closing = matrix.ok_cost(current, end_id)
        if closing is None:
            return None
        legs.append(_leg(matrix, current, end_id, len(legs)))
        chain.append(end_id)
    return {"method": METHOD_GREEDY, "order": chain, "legs": legs,
            "total_cost_mm": sum(leg["cost_mm"] for leg in legs),
            "route_status": "SOLVED", "unavailable_edges": []}


def solve_route(matrix: CostMatrix, station_ids: Sequence[str], *, mode: str,
                fixed_order: Sequence[str] = (), precedence: Sequence = (),
                start_id: str = "START", end_id: str | None = None) -> dict:
    """Order ``station_ids`` over ``matrix`` and return the route document.

    Raises ``PlanError`` for malformed requests.  The matrix is authoritative:
    an edge the matrix does not carry is simply ``NOT_COMPUTED`` at access
    time, so a caller-supplied matrix may cover more or fewer nodes than the
    plan needs — the gaps surface as honest leg statuses, never as invented
    costs.  A route that cannot be backed by OK costs is reported
    ``UNRESOLVED`` with the concrete unavailable edges — never a fabricated
    order or a fabricated total.
    """
    if mode not in (METHOD_FIXED, "OPTIMIZE"):
        raise PlanError("VISIT_MODE_INVALID", f"unknown visit mode {mode!r}", "/visit/mode")
    if len(set(station_ids)) != len(station_ids):
        raise PlanError("DUPLICATE_STATION_ID", "station ids must be unique", "/route")

    if mode == METHOD_FIXED:
        if set(fixed_order) != set(station_ids) or len(fixed_order) != len(station_ids):
            raise PlanError("INCOMPLETE_FIXED_ORDER",
                            "FIXED requires fixed_order naming every station exactly once",
                            "/visit/fixed_order")
        return _fixed_order(matrix, station_ids, list(fixed_order), precedence,
                            start_id, end_id)

    dependencies = _checked_precedence(station_ids, precedence)
    internal_pairs = {(a, b) for a in station_ids for b in station_ids if a != b}
    if end_id is not None:
        internal_pairs |= {(station_id, end_id) for station_id in station_ids}
        internal_pairs |= {(start_id, end_id)}
    internal_pairs |= {(start_id, station_id) for station_id in station_ids}
    unavailable = matrix.non_ok_pairs(internal_pairs)

    solved = None
    if len(station_ids) <= DP_STATION_LIMIT:
        solved = _exact_dp(matrix, station_ids, dependencies, start_id, end_id)
    else:
        solved = _greedy(matrix, station_ids, dependencies, start_id, end_id)
    if solved is None:
        # No all-OK chain exists.  OPTIMIZE must not invent an order over
        # missing costs: report the blocking edges instead.
        return {
            "method": METHOD_EXACT_DP if len(station_ids) <= DP_STATION_LIMIT else METHOD_GREEDY,
            "order": None, "legs": [], "total_cost_mm": None,
            "route_status": "UNRESOLVED",
            "unavailable_edges": [f"{a}>{b}" for a, b in unavailable],
        }
    return solved

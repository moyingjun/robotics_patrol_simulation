"""P2-E: route preview — start anchor, ordered stations, HOME return.

The route document is a *preview*, not a plan with motion authority:

* ``cost_basis`` and ``estimated`` travel with every route: a route over an
  ``EUCLIDEAN_ESTIMATE`` matrix is marked ``estimated: true`` at route level
  and per leg, and ``nav2_invoked`` is always false in this candidate.
* The HOME return leg exists only when ``end_policy`` is ``HOME`` and the
  matrix carries the last-station -> HOME edge.  A missing edge is reported
  ``HOME_COST_NOT_COMPUTED``; an explicit ``NO_PATH`` edge is
  ``HOME_UNREACHABLE``.  In both cases the route stays ``UNRESOLVED`` and no
  total cost is emitted — a partial sum would look like a complete plan.
* ``STAY`` ends the route at the last station and never mentions HOME.
"""

from __future__ import annotations

from typing import Mapping, Sequence

from costing import (BASIS_NAV2, CostMatrix, HOME_NODE, OK, START_NODE, NO_PATH,
                     NOT_COMPUTED, matrix_document)
from diagnostics import PlanError, issue
from ordering import solve_route

POLICY_HOME = "HOME"
POLICY_STAY = "STAY"


def _pose_xy(pose: Mapping | None) -> dict | None:
    if pose is None:
        return None
    return {"x_mm": pose["x_mm"], "y_mm": pose["y_mm"]}


def build_route(matrix: CostMatrix | None, stations: Sequence[Mapping], *, mode: str,
                fixed_order: Sequence[str] = (), precedence: Sequence = (),
                start_pose: Mapping | None = None,
                home_pose: Mapping | None = None,
                end_policy: str | None = None) -> dict:
    """Assemble the full route document for the planned stations.

    ``matrix=None`` means no cost data was requested: with FIXED the intended
    order is kept and every leg is ``NOT_COMPUTED``; with OPTIMIZE the route is
    ``UNRESOLVED`` (an order over missing costs would be fabrication).
    """
    if end_policy is None:
        end_policy = POLICY_HOME if home_pose is not None else POLICY_STAY
    if end_policy not in (POLICY_HOME, POLICY_STAY):
        raise PlanError("END_POLICY_INVALID",
                        f"end_policy must be HOME or STAY, got {end_policy!r}", "/end_policy")
    if end_policy == POLICY_HOME and home_pose is None:
        raise PlanError("HOME_REQUIRED",
                        "end_policy HOME needs a home pose", "/home")
    if stations and start_pose is None:
        return {
            "policy": end_policy, "method": None, "order": None, "legs": [],
            "total_cost_mm": None, "route_status": "UNRESOLVED",
            "unavailable_edges": [], "cost_basis": None, "estimated": None,
            "nav2_invoked": False,
            "unresolved_reasons": [{"code": "ROUTE_START_MISSING",
                                    "message": "no start pose was supplied, so no leg "
                                               "costs can be anchored"}],
        }

    station_ids = [station["id"] for station in stations]
    end_id = HOME_NODE if end_policy == POLICY_HOME else None

    if matrix is None:
        if mode == "FIXED":
            chain = [START_NODE] + list(fixed_order)
            if end_id is not None:
                chain.append(end_id)
            legs = [{"index": i, "from": chain[i], "to": chain[i + 1],
                     "status": NOT_COMPUTED} for i in range(len(chain) - 1)]
            reasons = [{"code": "ROUTE_COST_UNAVAILABLE",
                        "message": "no cost data was supplied; legs are "
                                   "NOT_COMPUTED, not estimated"}]
            if end_id is not None:
                reasons.append({"code": "HOME_COST_NOT_COMPUTED",
                                "message": "the HOME return has no cost data"})
            return {
                "policy": end_policy, "method": "FIXED", "order": chain, "legs": legs,
                "total_cost_mm": None, "route_status": "UNRESOLVED",
                "unavailable_edges": [f"{leg['from']}>{leg['to']}" for leg in legs],
                "cost_basis": None, "estimated": None, "nav2_invoked": False,
                "unresolved_reasons": reasons,
            }
        return {
            "policy": end_policy, "method": None, "order": None, "legs": [],
            "total_cost_mm": None, "route_status": "UNRESOLVED",
            "unavailable_edges": [], "cost_basis": None, "estimated": None,
            "nav2_invoked": False,
            "unresolved_reasons": [{"code": "ROUTE_COST_UNAVAILABLE",
                                    "message": "OPTIMIZE cannot order stations without "
                                               "cost data"}],
        }

    solved = solve_route(matrix, station_ids, mode=mode, fixed_order=fixed_order,
                         precedence=precedence, start_id=START_NODE, end_id=end_id)

    reasons = []
    if solved["route_status"] != "SOLVED":
        for edge in solved["unavailable_edges"]:
            from_id, to_id = edge.split(">")
            status = matrix.get(from_id, to_id).status
            code = "ROUTE_LEG_UNREACHABLE" if status == NO_PATH else "ROUTE_LEG_COST_MISSING"
            if to_id == HOME_NODE or from_id == HOME_NODE:
                code = "HOME_UNREACHABLE" if status == NO_PATH else "HOME_COST_NOT_COMPUTED"
            reasons.append({"code": code, "edge": edge, "status": status})

    estimated = matrix.basis != BASIS_NAV2
    document = {
        "policy": end_policy,
        "method": solved["method"],
        "order": solved["order"],
        "legs": solved["legs"],
        "total_cost_mm": solved["total_cost_mm"],
        "route_status": solved["route_status"],
        "unavailable_edges": solved["unavailable_edges"],
        "cost_basis": matrix.basis,
        "estimated": estimated,
        "nav2_invoked": False,
        "unresolved_reasons": reasons,
        "nodes": [_pose_document(START_NODE, start_pose)]
                 + [{"id": station["id"], "pose": dict(station["pose"])} for station in stations]
                 + ([_pose_document(HOME_NODE, home_pose)] if end_policy == POLICY_HOME else []),
    }
    return document


def _pose_document(node_id: str, pose: Mapping | None) -> dict:
    document = {"id": node_id}
    if pose is not None:
        document["pose"] = {key: pose[key] for key in ("x_mm", "y_mm") if key in pose}
        if "yaw_urad" in pose:
            document["pose"]["yaw_urad"] = pose["yaw_urad"]
    return document


def route_issues(route: Mapping | None) -> list:
    """Non-fatal findings derived from a route document."""
    if route is None:
        return []
    issues = []
    if route.get("estimated"):
        issues.append(issue("ROUTE_COST_IS_ESTIMATE",
                            "route costs are straight-line estimates (EUCLIDEAN_ESTIMATE), "
                            "not Nav2 path costs", "/costs"))
    if route["route_status"] == "SOLVED":
        return issues
    for reason in route["unresolved_reasons"]:
        message = reason["message"] if "message" in reason else \
            f"leg {reason.get('edge', '?')} is {reason.get('status', 'not OK')}"
        issues.append(issue(reason["code"], message, "/costs"))
    return issues

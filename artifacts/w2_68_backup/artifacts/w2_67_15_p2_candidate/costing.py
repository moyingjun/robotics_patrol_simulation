"""P2-C: directed path-cost matrix — honest statuses, no invented distances.

A cost edge carries one of the four statuses the TaskPlan compiler design
freezes for ``PathResult``:

    OK           measured/planned cost available            (``cost_mm`` set)
    NO_PATH      the planner formally reported unreachable  (no cost)
    UNKNOWN      the attempt failed without a verdict       (no cost)
    NOT_COMPUTED no data was ever supplied for this edge    (no cost)

Only an ``OK`` edge may carry a cost, and only a matrix whose ``basis`` is
``NAV2_MEASURED`` represents real navigation cost.  ``EUCLIDEAN_ESTIMATE``
matrices are built by :func:`euclidean_estimate_matrix` for preview purposes
only; every route that consumes them is labelled ``estimated: true``.  This
module will never convert a straight-line distance into a claimed Nav2 cost.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Iterable, Mapping

from _upstream import region_geometry as rg
from diagnostics import PlanError

OK = "OK"
NO_PATH = "NO_PATH"
UNKNOWN = "UNKNOWN"
NOT_COMPUTED = "NOT_COMPUTED"
NON_OK = (NO_PATH, UNKNOWN, NOT_COMPUTED)

BASIS_NAV2 = "NAV2_MEASURED"
BASIS_ESTIMATE = "EUCLIDEAN_ESTIMATE"
BASIS_EXTERNAL = "EXTERNAL_DECLARED"
BASES = (BASIS_NAV2, BASIS_ESTIMATE, BASIS_EXTERNAL)

START_NODE = "START"
HOME_NODE = "HOME"


@dataclass(frozen=True)
class CostEdge:
    from_id: str
    to_id: str
    status: str
    cost_mm: int | None
    basis: str | None

    def as_dict(self) -> dict:
        document = {"from": self.from_id, "to": self.to_id, "status": self.status}
        if self.status == OK:
            document["cost_mm"] = self.cost_mm
            if self.basis:
                document["basis"] = self.basis
        return document


class CostMatrix:
    """Immutable directed cost matrix over explicit node IDs.

    ``get(a, b)`` never raises for an absent pair: it returns a NOT_COMPUTED
    edge, because "no data" is a fact about the input, not an error of the
    caller.  Unknown node IDs, malformed edges and inconsistent statuses are
    caller errors and raise.
    """

    def __init__(self, nodes: Iterable[str], edges: Mapping[tuple, CostEdge], *,
                 basis: str | None):
        self._nodes = frozenset(nodes)
        self._edges = dict(edges)
        self.basis = basis

    @property
    def nodes(self) -> frozenset:
        return self._nodes

    def get(self, from_id: str, to_id: str) -> CostEdge:
        edge = self._edges.get((from_id, to_id))
        if edge is not None:
            return edge
        return CostEdge(from_id, to_id, NOT_COMPUTED, None, None)

    def ok_cost(self, from_id: str, to_id: str) -> int | None:
        edge = self.get(from_id, to_id)
        return edge.cost_mm if edge.status == OK else None

    def non_ok_pairs(self, pairs) -> tuple:
        """The subset of ``(a, b)`` pairs whose edge is not OK, sorted."""
        return tuple(sorted(pair for pair in pairs if self.get(*pair).status != OK))


def _require_node(matrix_nodes: set, node, field: str) -> str:
    if not isinstance(node, str) or not node:
        raise PlanError("COST_NODE_SHAPE", "edge endpoints must be non-empty strings", field)
    matrix_nodes.add(node)
    return node


def matrix_from_document(document: Mapping | None, *, field: str = "/costs") -> CostMatrix:
    """Build a CostMatrix from the request's ``costs`` document::

        {"mode": "MATRIX", "basis": "NAV2_MEASURED",
         "nodes": ["START", "view:obs_A1", "HOME"],          # optional
         "edges": [{"from": "START", "to": "view:obs_A1", "cost_mm": 1823},
                   {"from": "view:obs_A1", "to": "START", "status": "NO_PATH"}]}

    ``cost_mm`` implies ``status: OK``; an explicit non-OK status forbids a
    cost.  Self edges must be zero-cost.  Endpoints not in ``nodes`` are
    accepted and added — the planner cross-checks coverage against the plan's
    own node set later (``UNKNOWN_COST_NODE``).
    """
    if document is None:
        raise PlanError("COSTS_SHAPE", "costs document is required for mode MATRIX", field)
    if not isinstance(document, Mapping):
        raise PlanError("COSTS_SHAPE", "costs must be a JSON object", field)

    basis = document.get("basis", BASIS_EXTERNAL)
    if basis not in BASES:
        raise PlanError("COST_BASIS_INVALID",
                        f"costs.basis must be one of {', '.join(BASES)}", f"{field}/basis")

    nodes_raw = document.get("nodes", ())
    if not isinstance(nodes_raw, (list, tuple)) \
            or not all(isinstance(node, str) and node for node in nodes_raw):
        raise PlanError("COST_NODE_SHAPE", "costs.nodes must be an array of non-empty strings",
                        f"{field}/nodes")
    nodes: set = set(nodes_raw)

    edges_raw = document.get("edges", [])
    if not isinstance(edges_raw, (list, tuple)):
        raise PlanError("COST_EDGES_SHAPE", "costs.edges must be an array", f"{field}/edges")
    edges: dict = {}
    for index, row in enumerate(edges_raw):
        row_field = f"{field}/edges/{index}"
        if not isinstance(row, Mapping):
            raise PlanError("COST_EDGES_SHAPE", "edge row must be an object", row_field)
        from_id = _require_node(nodes, row.get("from"), f"{row_field}/from")
        to_id = _require_node(nodes, row.get("to"), f"{row_field}/to")
        cost = row.get("cost_mm")
        status = row.get("status", OK)
        if status not in (OK,) + NON_OK:
            raise PlanError("COST_STATUS_INVALID",
                            f"edge status must be one of OK, NO_PATH, UNKNOWN, NOT_COMPUTED",
                            f"{row_field}/status")
        if status == OK:
            if isinstance(cost, bool) or not isinstance(cost, int) or cost < 0:
                raise PlanError("COST_MM_INVALID",
                                "an OK edge needs an integer cost_mm >= 0", f"{row_field}/cost_mm")
            if from_id == to_id and cost != 0:
                raise PlanError("COST_SELF_NONZERO", "a self edge must cost 0 mm", f"{row_field}/cost_mm")
            edge_basis = row.get("basis", basis)
            if edge_basis not in BASES:
                raise PlanError("COST_BASIS_INVALID",
                                f"edge basis must be one of {', '.join(BASES)}", f"{row_field}/basis")
            edges[(from_id, to_id)] = CostEdge(from_id, to_id, OK, cost, edge_basis)
        else:
            if cost is not None:
                raise PlanError("COST_WITH_STATUS", f"a {status} edge must not carry cost_mm",
                                f"{row_field}/cost_mm")
            edges[(from_id, to_id)] = CostEdge(from_id, to_id, status, None, None)
    return CostMatrix(nodes, edges, basis=basis)


def euclidean_estimate_matrix(pose_by_id: Mapping[str, Mapping]) -> CostMatrix:
    """All-pairs straight-line matrix, labelled EUCLIDEAN_ESTIMATE everywhere.

    Costs come from the P1 kernel's ``distance_mm`` (integer, rounded up to the
    next millimetre).  These are NOT navigation costs: they ignore walls, racks,
    inflation and one-way structure, and every consumer must keep the
    ``EUCLIDEAN_ESTIMATE`` label attached to them.
    """
    ids = sorted(pose_by_id)
    edges = {}
    for from_id in ids:
        for to_id in ids:
            if from_id == to_id:
                edges[(from_id, to_id)] = CostEdge(from_id, to_id, OK, 0, BASIS_ESTIMATE)
            else:
                cost = rg.P1Geometry.distance_mm(pose_by_id[from_id], pose_by_id[to_id])
                edges[(from_id, to_id)] = CostEdge(from_id, to_id, OK, cost, BASIS_ESTIMATE)
    return CostMatrix(ids, edges, basis=BASIS_ESTIMATE)


def matrix_document(matrix: CostMatrix) -> dict:
    """Canonical document form of a matrix (used in digests and echoes)."""
    return {
        "basis": matrix.basis,
        "nodes": sorted(matrix.nodes),
        "edges": [matrix.get(a, b).as_dict() for a, b in sorted(matrix._edges)],
    }

"""C4 adapter over the shared C2 driver: leg evidence with honest rejection scope.

``driver_c2.leg_events`` matches a rejection when ``row.get("plan_id") ==
plan_id or row.get("uuid") == uuid``.  ``None == None`` is true, so an event
carrying neither field is charged to every leg.  Phase A writes
``navigation_error`` with ``uuid=self.active`` -- ``None`` when the error came
from planning and no goal was active -- so one unrelated planning error can
fail an otherwise perfect leg.  A real run (W2.67-15-S2-C4, run
w267s2c4_20261129T234358_3f0798c4) failed a slot leg that reached Nav2 status
4, settled within 7 cm and had no rejection of its own, for exactly this
reason.

A second, narrower case: ``c2.analyse_leg`` also judges a leg by
``gt_real_displacement`` -- GT path length >= max(0.35 m, half the planned
straight line).  For a leg whose whole plan is a short refinement in place
(the 2.6 cm slot leg A1-L1-C1 in the same run: plan start -> goal 1.7 cm,
turning ~1.2 rad), a threshold of 0.35 m is physically unreachable, so a
perfectly executed refinement is marked false.  The check keeps its meaning
where it applies; it is only skipped -- and said so, never relaxed to a pass
-- when the plan itself is shorter than 0.35 m.

Everything else is the frozen C2 behaviour, unchanged.  W2.67-15-S2-C2 is
historical evidence and is not edited; the fix lives in this adapter.
"""
from __future__ import annotations

import driver_c2 as c2

REJECTION_EVENTS = ("request_rejected", "navigation_error", "route_invalidated",
                    "live_input_invalidated", "review_invalidated")

# c2 requires GT displacement >= max(0.35, 0.5 * straight).  A plan shorter
# than this floor cannot satisfy it by construction.
SHORT_PLAN_M = 0.35


def scoped_rejections(rows, plan_id, uuid):
    """Rejections attributable to this leg, plus the ones that are not.

    A row belongs to this leg only when it carries this leg's plan_id or this
    leg's uuid -- both non-empty.  Unattributed events are reported separately
    so the run still shows them instead of silently dropping evidence.
    """
    mine, other = [], []
    for row in rows:
        if row.get("event") not in REJECTION_EVENTS:
            continue
        item = {"event": row.get("event"),
                "detail": row.get("detail") or row.get("reason"),
                "monotonic": row.get("monotonic")}
        if (plan_id and row.get("plan_id") == plan_id) or (uuid and row.get("uuid") == uuid):
            mine.append(item)
        else:
            other.append(item)
    return mine, other


def analyse_leg(run, plan, events, state, t_send, t_end, offset, target,
                from_name, to_name):
    record = c2.analyse_leg(run, plan, events, state, t_send, t_end, offset,
                            target, from_name, to_name)
    uuid = (record.get("action") or {}).get("uuid")
    mine, other = scoped_rejections(events, plan.get("plan_id"), uuid)
    record["checks"]["no_rejection"] = not mine
    # The live plan carries the length as "length_m" (c2's record renames it to
    # "path_length_m"); accept either, and only judge when one is present.
    planned = plan.get("length_m")
    if planned is None:
        planned = plan.get("path_length_m")
    if planned is not None and planned < SHORT_PLAN_M:
        # The 0.35 m floor cannot be met by a plan this short; the check would
        # measure the plan, not the execution.  Dropped from the pass/fail set
        # and recorded as not applicable -- never turned into a pass.
        record["checks"].pop("gt_real_displacement", None)
        record["not_applicable"] = {"gt_real_displacement":
                                    "planned path %.3f m < %.2f m floor"
                                    % (planned, SHORT_PLAN_M)}
    record["ok"] = all(record["checks"].values())
    record["rejections"] = mine
    if other:
        record["unattributed_rejections"] = other
    return record


# The rest is the shared adapter, re-exported so callers need one module.
Operator = c2.Operator
confirm_leg = c2.confirm_leg
read_state = c2.read_state
load_events = c2.load_events
write_json = c2.write_json

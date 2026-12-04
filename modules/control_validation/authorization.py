"""The preview binds task scope and per-station movement limits to the original hash."""
from math import dist, isfinite, pi, remainder

from planning import PlanningError

MAX_SHIFT_M = 1.10
MAX_YAW_CHANGE = .70
MAX_STATION_ADJUSTMENTS = 2
MAX_MISSION_ADJUSTMENTS = 5


def options(body):
    original = body.get("options")
    if original is not None and type(original) is not dict:
        raise PlanningError("任务选项不受支持")
    parsed = dict(original or {})
    automatic = parsed.pop("auto_recovery", False)
    strategy = parsed.pop("viewpoint_strategy", "dynamic")
    if type(automatic) is not bool or strategy not in ("dynamic", "fixed") or automatic and strategy == "fixed":
        raise PlanningError("观察位策略或授权无效")
    # This candidate uses the deterministic rule parser and no external model connection.
    if body.get("parser", "RULES") != "RULES":
        raise PlanningError("本候选使用规则解析")
    return {**body, "options": parsed}, automatic, strategy


def establish(item, enabled, strategy):
    return {"schema": "w211r2.viewpoint_authority.v1", "strategy": strategy, "allow_recovery": enabled,
            "targets": item["selected_targets"], "areas": item["area"], "continue_remaining": True,
            "failure_policy": "retain_unknown_and_return_home_if_safe",
            "max_mission_adjustments": MAX_MISSION_ADJUSTMENTS if enabled else 0,
            "stations": {row["name"]: {
                "rack": row["target"], "targets": row["slots"], "anchor": row["map"], "yaw": row["yaw"],
                "radius_m": MAX_SHIFT_M if enabled else 0.0, "max_yaw_delta_rad": MAX_YAW_CHANGE if enabled else 0.0,
                "max_adjustments": MAX_STATION_ADJUSTMENTS if enabled else 0}
                for row in item["target_observation_poses"]}}


def permitted(envelope, station, candidate, pending):
    boundary = envelope["stations"][station]
    if not envelope["allow_recovery"] or boundary["rack"] != candidate["target"]:
        return False
    if not pending or not pending <= set(boundary["targets"]) <= set(envelope["targets"]):
        return False
    point = candidate["map"]
    heading = candidate["yaw"]
    return (len(point) == 2 and all(isfinite(value) for value in (*point, heading))
            and dist(point, boundary["anchor"]) <= boundary["radius_m"] + 1e-9
            and abs(remainder(heading - boundary["yaw"], 2*pi)) <= boundary["max_yaw_delta_rad"] + 1e-9)

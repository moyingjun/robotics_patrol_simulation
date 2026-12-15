#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""B 站补拍选点的可达性守卫（纯逻辑，无 ROS / rclpy 依赖）。

背景
----
`patrol_worker.PatrolDriver.observe()` 的补拍循环原本直接按几何得分
（`_candidate_viewpoints`）出队并派发，派发前不问一句「这条路现在走不走得通」。
历史回执 w26717b_20261210T011201_1aea3287 与 w26717b_20261211T100534_0f1ab947
显示：4 个补拍点里 3 个分别在出发即失效、途中停滞、规划失败，真正到达的只有
1 个。候选的画面得分替代不了路径可达性。

本模块只做三件事，全部是纯函数，便于离线单测与回放：

1. `choose_reachable`：对候选队列做**有界**规划探测（默认每轮最多 3 次），
   探测失败的候选记为跳过并写明原因；在探测通过的候选里按
   「尚未确认货位的预估收益 / 总耗时」选一个派发。
2. `probe_budget` / `reroute_allowed`：把「探测次数上限」和「途中失效后
   重新验证的轮数上限」显式化，避免把省下的试错时间花在遍历所有候选上。
3. 明确的终止原因常量，供 worker 写入回执：没有安全路线时不是含糊的
   `NAV_UNREACHABLE`，而是 `NO_SAFE_ROUTE` + `pending_review`。

约定：预估可见不是已识别。这里只决定「去哪里试」，最终是否补回货位仍由
原始 ArUco 证据在 `_observe()` 里判定。
"""

from __future__ import annotations

MAX_PROBES_PER_ROUND = 3   # 每轮补拍最多做几次规划探测（不派发、不移动）
MAX_REROUTES = 3           # 途中失效后最多重新验证几轮（与既有 4 次派发预算对齐）

# 终止 / 跳过原因
NO_SAFE_ROUTE = "NO_SAFE_ROUTE"
SKIP_ALREADY_TRIED = "ALREADY_TRIED"
SKIP_PLANNING_FAILED = "PLANNING_FAILED"
SKIP_PROBE_BUDGET = "PROBE_BUDGET_EXHAUSTED"
SKIP_LOWER_SCORE = "LOWER_SCORE"
SKIP_REPREVIEW_FAILED = "REPREVIEW_FAILED"
SKIP_MAP_CHANGED = "MAP_CHANGED"

# 终止原因：探测预算用完但仍有候选没被探测（不是「无安全路线」）
PROBE_BUDGET_EXHAUSTED = "PROBE_BUDGET_EXHAUSTED"


def _num(value, default=0.0):
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        return default
    return float(value)


def travel_and_total(row, plan):
    """返回 (travel_s, total_s)。travel 优先用规划回执的 eta_s，缺失则回退。"""
    observe = _num(row.get("observe_s"), 8.0)
    eta = None
    if isinstance(plan, dict):
        if plan.get("eta_s") is not None:
            eta = _num(plan.get("eta_s"), None)
        elif plan.get("length_m") is not None:
            # 与 operator_service 预览同口径的名义速度 0.18 m/s
            eta = _num(plan.get("length_m"), 0.0) / 0.18
    if eta is None:
        eta = _num(row.get("travel_s"), 0.0)
    return eta, eta + observe


def gain_per_second(row, plan):
    """预估每秒新增可见目标数；总耗时非正时记 0。"""
    gain = _num(row.get("gain"), 0.0)
    _, total = travel_and_total(row, plan)
    if total <= 0:
        return 0.0
    return gain / total


def sort_key(row, plan):
    """排序键：每秒收益降序 -> 总耗时升序 -> 预估目标数降序 -> 标签字典序。"""
    _, total = travel_and_total(row, plan)
    return (-gain_per_second(row, plan), total, -_num(row.get("gain"), 0.0),
            str(row.get("alternate", "")))


def choose_reachable(rows, probe, *, tried=(), max_probes=MAX_PROBES_PER_ROUND):
    """有界探测 + 可达点内按收益/耗时选择。

    参数
    ----
    rows       : 候选队列（每项含 alternate / map / yaw / gain / observe_s）
    probe      : 规划探测回调，返回规划回执 dict 或 None（不可达/未验证）
    tried      : 已派发过的目标坐标序列（不再重复探测、不重复派发）
    max_probes : 本轮最多探测几个候选

    返回
    ----
    dict::

        {
          "chosen": 选中的候选 dict 或 None,
          "plan":   对应的规划回执 dict 或 None,
          "probes": 本轮实际规划探测次数,
          "skipped": [{"side", "map", "reason"}, ...] 未派发候选及原因,
          "reachable": [side, ...] 探测通过但未选中的候选,
        }
    """
    tried_keys = {tuple(item) for item in tried}
    skipped = []
    reachable = []
    probes = 0
    preview_side = None  # operator 只保留最后一张预览：最近一次成功探测的点

    for row in rows:
        key = tuple(row.get("map") or ())
        if key in tried_keys:
            skipped.append({"side": row.get("alternate"), "map": list(key),
                            "reason": SKIP_ALREADY_TRIED})
            continue
        if probes >= max_probes:
            skipped.append({"side": row.get("alternate"), "map": list(key),
                            "reason": SKIP_PROBE_BUDGET})
            continue
        probes += 1
        try:
            plan = probe(row)
        except Exception:
            plan = None
        if plan is None:
            skipped.append({"side": row.get("alternate"), "map": list(key),
                            "reason": SKIP_PLANNING_FAILED})
            continue
        preview_side = row.get("alternate")
        reachable.append((row, plan, probes))

    if not reachable:
        return {"chosen": None, "plan": None, "probes": probes,
                "skipped": skipped, "reachable": [], "preview_side": preview_side}

    reachable.sort(key=lambda item: sort_key(item[0], item[1]))
    chosen, plan, chosen_probe = reachable[0]
    for row, _, _probe in reachable[1:]:
        skipped.append({"side": row.get("alternate"), "map": list(row.get("map") or ()),
                        "reason": SKIP_LOWER_SCORE})
    return {
        "chosen": chosen,
        "plan": plan,
        "probes": probes,
        "skipped": skipped,
        "reachable": [row.get("alternate") for row, _, _probe in reachable],
        "preview_side": preview_side,
        # Even a failed preview may follow an accepted draft and revoke
        # the previous ticket. Only the exact last attempt can be reused.
        "chosen_is_last_probe": chosen_probe == probes,
    }


def has_unprobed(skipped):
    """本轮是否还有候选因探测预算用完而没被探测（区别于「全部探测失败」）。"""
    return any(item.get("reason") == SKIP_PROBE_BUDGET for item in skipped)


def reroute_allowed(reroutes):
    """途中失效后是否还允许再验证一轮（有界）。

    语义：累计途中失效次数 <= MAX_REROUTES 时仍可换点重试，超过则停止尝试。
    与既有「最多 4 次派发」的预算对齐，不会无限重试。
    """
    return int(reroutes) <= MAX_REROUTES


def termination_after_exhausted(attempts, remaining, max_attempts=4):
    """循环退出后的兜底终止原因（与旧逻辑保持同名，新增 NO_SAFE_ROUTE）。"""
    if not remaining:
        return "ALL_CONFIRMED"
    if attempts >= max_attempts:
        return "BUDGET_EXHAUSTED"
    return "CANDIDATES_EXHAUSTED"

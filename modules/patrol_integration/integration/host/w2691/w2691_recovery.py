#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""W2.69.1 candidate — costmap-aware recovery point scoring (pure).

Baseline `aisle_recovery_goal()` returns ONE point built from a fixed geometric
vector toward HOME (dx clamped to ±0.65 m, dy to ±0.30 m), with no costmap
query, no clearance, no heading consideration and a hard `max_plan_length_m`
of 1.25 m.  The only real observation of it (w26717b_20261204T044942, B1)
succeeded in leaving the stall yet the very next attempt at the original goal
was cancelled as "route no longer safe".

This module scores a small deterministic ring of candidate retreat points with:
  * static-map clearance (distance to the nearest non-free cell),
  * live-costmap cost (blocked / inflated cells are penalised),
  * heading change needed to face the original goal from the candidate,
  * optional trace of already-failed candidates (avoid repeats).

It never publishes motion.  A candidate is only a *suggestion*; the frozen
preview → confirm → operator safety chain still decides.

Inputs are plain arrays/dicts so the module is testable without ROS:
  static_free : 2-D bool array (True = free)
  cost_cells  : dict[(i, j)] -> int   (0 free, 1..252 inflated, 253/254 lethal)
  grid        : dict with origin_x/y, resolution, width, height
"""
from __future__ import annotations

import heapq
import math

LETHAL = 253
UNKNOWN = 255


def _idx(px, py, grid):
    res = grid["resolution"]
    i = int(math.floor((px - grid["origin_x"]) / res))
    j = int(math.floor((py - grid["origin_y"]) / res))
    return i, j


def clearance_m(static_free, cost_cells, grid, px, py):
    """Cheap local clearance: largest open square radius (in cells) around p.

    Bounded BFS over the free set; returns metres.  A lethal/unknown cost cell
    is treated as blocked.  Bounded to 1.5 m (30 cells at 0.05 m) because the
    retreat ring is at most ~1.0 m.
    """
    i, j = _idx(px, py, grid)
    h, w = len(static_free), len(static_free[0])
    if not (0 <= i < w and 0 <= j < h):
        return 0.0
    max_cells = int(1.5 / grid["resolution"])
    seen = {(i, j)}
    heap = [(0.0, i, j)]
    while heap:
        d, ci, cj = heapq.heappop(heap)
        if d > max_cells:
            return d * grid["resolution"]
        for di in (-1, 0, 1):
            for dj in (-1, 0, 1):
                ni, nj = ci + di, cj + dj
                if not (0 <= ni < w and 0 <= nj < h) or (ni, nj) in seen:
                    continue
                seen.add((ni, nj))
                if not static_free[nj][ni]:
                    return d * grid["resolution"]
                if cost_cells.get((ni, nj), 0) >= LETHAL:
                    return d * grid["resolution"]
                heapq.heappush(heap, (d + 1.0, ni, nj))
    return max_cells * grid["resolution"]


def cost_penalty(cost_cells, grid, px, py):
    """Sum of the 3x3 cost neighbourhood, normalised to 0..1 (255 = worst)."""
    i, j = _idx(px, py, grid)
    total = 0
    for di in (-1, 0, 1):
        for dj in (-1, 0, 1):
            value = cost_cells.get((i + di, j + dj), 0)
            total += 255 if value == UNKNOWN else min(value, 254)
    return total / (9.0 * 255.0)


def wrap(angle):
    return (angle + math.pi) % (2 * math.pi) - math.pi


def retreat_candidates(x, y, yaw, goal_xy, *, radius_m=0.75, count=12,
                       trace=()):
    """Ring of retreat points around the stall, in the direction of HOME.

    Half the ring faces the HOME side (the baseline's idea), half is uniform,
    so a blocked aisle side is not fatal.  Deterministic order.
    """
    gx, gy = goal_xy
    base = math.atan2(gy - y, gx - x)
    angles = [base] + [base + math.pi * k / 6.0 for k in range(1, 7)]
    angles += [base + math.pi + math.pi * k / 6.0 for k in range(0, 6)]
    rows = []
    seen = set()
    for index, angle in enumerate(angles[:count]):
        px = round(x + radius_m * math.cos(angle), 3)
        py = round(y + radius_m * math.sin(angle), 3)
        key = (px, py)
        if key in seen or any(abs(px - tx) < 0.05 and abs(py - ty) < 0.05
                              for tx, ty in trace):
            continue
        seen.add(key)
        heading = math.atan2(gy - py, gx - px)
        rows.append({
            "candidate_id": f"retreat_{index:02d}",
            "x": px, "y": py,
            "heading_to_goal_rad": round(heading, 5),
            "yaw_delta_rad": round(abs(wrap(heading - yaw)), 5),
            "distance_from_stall_m": round(math.hypot(px - x, py - y), 3),
            "repeat": False,
        })
    return rows


def score_candidates(static_free, cost_cells, grid, x, y, yaw, goal_xy, *,
                     trace=(), radius_m=0.75, min_clearance_m=0.27,
                     max_yaw_delta_rad=1.2):
    """Score the retreat ring; return ranked feasible candidates.

    Rejection rules (all deterministic and explainable):
      * clearance < robot radius 0.22 + 0.05 margin,
      * cost neighbourhood is lethal/unknown,
      * the heading change needed to go back toward the goal is too large
        (the robot would arrive facing away and burn a rotate-in-place cycle).
    """
    rows = []
    for cand in retreat_candidates(x, y, yaw, goal_xy, radius_m=radius_m,
                                   trace=trace):
        clear = clearance_m(static_free, cost_cells, grid, cand["x"], cand["y"])
        if clear < min_clearance_m:
            rows.append({**cand, "feasible": False,
                         "reject": "CLEARANCE", "clearance_m": round(clear, 3)})
            continue
        penalty = cost_penalty(cost_cells, grid, cand["x"], cand["y"])
        if penalty >= 0.99:
            rows.append({**cand, "feasible": False,
                         "reject": "BLOCKED_COST", "clearance_m": round(clear, 3)})
            continue
        if cand["yaw_delta_rad"] > max_yaw_delta_rad:
            rows.append({**cand, "feasible": False,
                         "reject": "HEADING", "clearance_m": round(clear, 3)})
            continue
        # Lower score is better: prefer clearance, low cost, small turn, short hop.
        score = (1.0 - min(clear, 1.5) / 1.5) * 2.0 + penalty * 1.5 \
            + 0.3 * cand["yaw_delta_rad"] + 0.2 * cand["distance_from_stall_m"]
        rows.append({**cand, "feasible": True, "reject": None,
                     "clearance_m": round(clear, 3),
                     "cost_penalty": round(penalty, 4),
                     "score": round(score, 4)})
    rows.sort(key=lambda r: (not r["feasible"],
                             r.get("score", 1e9),
                             r["candidate_id"]))
    return rows


def choose_retreat(static_free, cost_cells, grid, x, y, yaw, goal_xy, **kwargs):
    """The single best feasible retreat, or None (do not invent a point)."""
    for row in score_candidates(static_free, cost_cells, grid, x, y, yaw,
                                goal_xy, **kwargs):
        if row["feasible"]:
            return row
    return None

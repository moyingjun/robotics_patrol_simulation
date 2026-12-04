"""Find safe known-free approaches to reachable unknown-space boundaries."""
from collections import deque
from dataclasses import dataclass
from math import atan2, ceil, dist

from w266_map_contract import cell_center_to_map, map_to_cell

CARDINAL = ((1, 0), (-1, 0), (0, 1), (0, -1))


@dataclass(frozen=True)
class FrontierGoal:
    x: float
    y: float
    yaw: float
    frontier_cells: int
    gain_cells: int


def neighbors(cell, width, height):
    i, j = cell
    for di, dj in CARDINAL:
        q = i + di, j + dj
        if 0 <= q[0] < width and 0 <= q[1] < height:
            yield q


def goals(grid, costmap, start, prior=(), limit=18, survey_from=None):
    info, values = grid.info, grid.data
    width, height = info.width, info.height

    def val(cell):
        return values[cell[1], cell[0]]

    source = map_to_cell(*start, info)
    if val(source) != 0:
        return []
    queue, visited, boundary = deque([source]), {source}, set()
    while queue:
        cell = queue.popleft()
        for q in neighbors(cell, width, height):
            state = val(q)
            if state < 0:
                boundary.add(cell)
            elif state == 0 and q not in visited:
                queue.append(q)
                visited.add(q)

    clusters = []
    while boundary:
        group, waiting = [], deque([min(boundary)])
        boundary.remove(waiting[0])
        while waiting:
            cell = waiting.popleft()
            group.append(cell)
            for q in neighbors(cell, width, height):
                if q in boundary:
                    boundary.remove(q)
                    waiting.append(q)
        if len(group) >= 4:
            clusters.append(group)

    results = []
    stride = max(1, ceil(.075 / info.resolution))
    stand_off = ceil(1.05 / info.resolution)
    scan = ceil(.65 / info.resolution)
    for cluster in sorted(clusters, key=lambda c: (-len(c), min(c)))[:12]:
        i_mid = sum(i for i, _ in cluster) / len(cluster)
        j_mid = sum(j for _, j in cluster) / len(cluster)
        i, j = min(cluster, key=lambda q: dist(q, (i_mid, j_mid)))
        edge = cell_center_to_map(i, j, info)
        tries = []
        gain = sum(1 for xx in range(max(0, i - scan), min(i + scan + 1, width))
                   for yy in range(max(0, j - scan), min(j + scan + 1, height))
                   if val((xx, yy)) < 0)
        for y in range(max(j - stand_off, 0), min(j + stand_off + 1, height), stride):
            for x in range(max(i - stand_off, 0), min(i + stand_off + 1, width), stride):
                if (x, y) not in visited:
                    continue
                target = cell_center_to_map(x, y, info)
                clearance = costmap.value(*target)
                if (dist(target, start) < .42 or any(dist(target, p) < .48 for p in prior)
                        or clearance is None or clearance >= 253
                        or not grid.clear(*target) or not costmap.clear(*target)):
                    continue

                heading = atan2(edge[1] - target[1], edge[0] - target[0])
                score = gain * info.resolution ** 2 / (dist(target, edge) + .3)
                progress = dist(target, survey_from) if survey_from is not None else 0
                tries.append((score, FrontierGoal(*target, heading, len(cluster), gain), progress))
        kept = []
        ordered = sorted(tries, key=lambda item: (item[2] < .55, -item[2] if item[2] >= .55 else 0,
                                                  -item[0], item[1].x, item[1].y))
        for score, candidate, progress in ordered:
            if all(dist((candidate.x, candidate.y), (g.x, g.y)) >= .42 for g in kept):
                kept.append(candidate)
                results.append((score, candidate, progress))
                if len(kept) == 3:
                    break
    ranked = sorted(results, key=lambda item: (item[2] < .55, -item[0], item[1].x, item[1].y))
    return [goal for _, goal, _ in ranked[:limit]]

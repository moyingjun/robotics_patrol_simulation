"""Single-use confirmation for paths computed by the existing Nav2 preview."""

from dataclasses import dataclass
from math import dist, isfinite
from threading import Lock
from time import monotonic
from uuid import uuid4

from motion import Denied, Lease, Owner, Run


def coordinates(point, dimensions):
    if not isinstance(point, (list, tuple)) or len(point) != dimensions:
        raise Denied("invalid pose")
    if any(type(v) not in (int, float) or not isfinite(v) for v in point):
        raise Denied("invalid pose")
    return tuple(point)


@dataclass(frozen=True)
class Route:
    plan_id: str
    run: Run
    map_id: str
    client: str
    start: tuple[float, float]
    waypoints: tuple[tuple[float, float, float], ...]
    expires: float
    generation: int


@dataclass(frozen=True)
class Dispatch:
    lease: Lease
    action: str
    goal_uuid: str
    poses: tuple[tuple[float, float, float], ...]


class RouteGate:
    """Accept trusted planner output in process. Browser confirmation only carries an ID."""

    PREVIEW_TTL_S = 15.0
    MAX_START_DRIFT_M = 0.20
    MAX_PENDING = 64

    def __init__(self, motion, clock=monotonic):
        self._motion = motion
        self._clock = clock
        self._plans = {}
        self._lock = Lock()

    def remember_nav2_preview(self, run, client, start, result):
        """Call with output of W2.67-07 Console.preview, never with browser JSON."""
        if (run.port != 8848 or not isinstance(client, str) or not client
                or result.get("source") != "NAV2" or result.get("run_id") != run.run_id
                or not isinstance(result.get("map_id"), str) or not result["map_id"]):
            raise Denied("same-run Nav2 preview required")
        origin = coordinates(start, 2)
        raw_poses = result.get("waypoints")
        path = result.get("path")
        if not isinstance(raw_poses, list) or not 1 <= len(raw_poses) <= 24:
            raise Denied("invalid planned goals")
        if not isinstance(path, (list, tuple)) or not 1 <= len(path) <= 50000:
            raise Denied("invalid Nav2 path")
        poses = tuple(coordinates((p.get("x"), p.get("y"), p.get("yaw")), 3)
                      for p in raw_poses if isinstance(p, dict))
        if len(poses) != len(raw_poses) or dist(origin, coordinates(path[0], 2)) > 0.25:
            raise Denied("Nav2 path does not start at the preview pose")
        if dist(poses[-1][:2], coordinates(path[-1], 2)) > 0.25:
            raise Denied("Nav2 path does not reach the preview goal")
        with self._lock:
            now = self._clock()
            self._plans = {key: value for key, value in self._plans.items() if value.expires > now}
            if len(self._plans) >= self.MAX_PENDING:
                raise Denied("too many pending previews")
            route = Route(uuid4().hex, run, result["map_id"], client, origin, poses,
                          now + self.PREVIEW_TTL_S, self._motion.generation())
            self._plans[route.plan_id] = route
            return route

    def authorize(self, plan_id, *, run, map_id, client, current_xy, confirmed):
        if confirmed is not True or not isinstance(plan_id, str):
            raise Denied("explicit preview confirmation required")
        here = coordinates(current_xy, 2)
        with self._lock:
            route = self._plans.get(plan_id)
            if (route is None or route.expires <= self._clock()
                    or (route.run, route.map_id, route.client) != (run, map_id, client)
                    or dist(route.start, here) > self.MAX_START_DRIFT_M):
                raise Denied("preview expired or robot position or identity changed")
            goal_uuid = uuid4().hex
            lease = self._motion.claim(run, Owner.NAV2, client, map_id=map_id, goals={goal_uuid},
                                       generation=route.generation)
            del self._plans[plan_id]
            action = "/navigate_to_pose" if len(route.waypoints) == 1 else "/navigate_through_poses"
            return Dispatch(lease, action, goal_uuid, route.waypoints)

    def discard(self, run):
        with self._lock:
            self._plans = {key: value for key, value in self._plans.items() if value.run != run}

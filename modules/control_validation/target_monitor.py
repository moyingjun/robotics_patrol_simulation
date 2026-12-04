"""Confirm occupied target footprints from consecutive fresh Nav2 costmaps."""
from dataclasses import dataclass
from math import atan2, floor
from time import monotonic

import numpy as np
from nav2_msgs.msg import Costmap
from rclpy.qos import DurabilityPolicy, QoSProfile

from w266_map_contract import MapInfo, map_to_grid_xy
from viewpoints import CLEARANCE, FOOTPRINT, Grid
from w266_stop_control import write_record

DWELL_S = 1.25
MIN_UPDATES = 2
MAX_SAMPLE_GAP_S = 2.4


@dataclass
class Track:
    stamp: tuple | None = None
    first: float | None = None
    last_at: float | None = None
    count: int = 0


def map_from_message(raw):
    m, p = raw.metadata, raw.metadata.origin
    q = p.orientation
    info = MapInfo(m.size_x, m.size_y, m.resolution, p.position.x, p.position.y,
                   atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y**2 + q.z**2)))
    return Grid(info, np.asarray(raw.data).reshape(info.height, info.width), lambda v: v == 254)


def footprint_state(grid, point):
    x, y = map_to_grid_xy(*point, grid.info)
    res = grid.info.resolution
    radius = FOOTPRINT + CLEARANCE
    if min(x, y, grid.info.width*res - x, grid.info.height*res - y) < radius:
        return None, None, None
    value = grid.value(*point)
    if value is None or value == 255:
        return None, None, None
    return value >= 253 or not grid.clear(*point), int(value), (floor(x/res), floor(y/res))


class InvalidationMonitor:
    def __init__(self, node, folder, run_id, plan_hash, emit, read):
        self.folder, self.run_id, self.plan_hash, self.emit, self.read = folder, run_id, plan_hash, emit, read
        self.identity = None
        self.sent = False
        self.tracks = {}
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.subscription = node.create_subscription(Costmap, "/global_costmap/costmap_raw",
            lambda raw: self.on_map(raw, "global"), qos)

    def on_map(self, raw, source):
        active = self.read(self.folder / "viewpoint-active.json", {})
        dispatch, uid = active.get("dispatch"), active.get("action_uuid")
        if not (active.get("in_flight") and uid and dispatch):
            self.identity = None
            return
        now = monotonic()
        key = (dispatch, uid)
        if self.identity != key:
            self.identity = key
            self.tracks = {}
            self.sent = False
        if raw.header.frame_id != "map":
            # A rolling odom-frame grid cannot safely prove a map-frame footprint.
            return
        track = self.tracks.setdefault(source, Track())
        stamp = (raw.header.stamp.sec, raw.header.stamp.nanosec)
        if stamp == (0, 0) or track.stamp is not None and stamp <= track.stamp:
            return
        track.stamp = stamp
        if track.last_at is not None and now - track.last_at > MAX_SAMPLE_GAP_S:
            track.first, track.count = None, 0
        track.last_at = now
        grid = map_from_message(raw)
        goal = active["map"]
        occupied, value, cell = footprint_state(grid, goal)
        if not occupied:
            if track.count:
                event = "goal_occupancy_cleared" if occupied is False else "goal_occupancy_unobserved"
                self.emit(event, dispatch=dispatch, uuid=uid, count=track.count, source=source,
                          duration_s=now-track.first, stamp=stamp, center_cost=value)
            track.first, track.count = None, 0
            return
        if self.sent:
            return
        track.first = track.first if track.first is not None else now
        track.count += 1
        fields = {"dispatch": dispatch, "uuid": uid, "candidate": active["candidate"], "map": goal,
                  "run_id": self.run_id, "plan_hash": self.plan_hash, "costmap_stamp": stamp, "source": source,
                  "goal_cell": cell, "center_cost": value, "observations": track.count,
                  "occupied_for_s": now-track.first}
        self.emit("goal_occupied_costmap", **fields)
        if track.count >= MIN_UPDATES and now-track.first >= DWELL_S:
            write_record(self.folder / "viewpoint-blocked.json", {**fields, "monotonic": now})
            self.sent = True
            self.emit("active_viewpoint_invalidated", **fields)

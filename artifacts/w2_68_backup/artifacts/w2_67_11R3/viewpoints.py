"""Project shelf openings into the calibrated camera and screen the live grids."""
from collections import defaultdict
from dataclasses import dataclass
from math import atan2, ceil, cos, dist, floor, hypot, pi, sin
import sys
from time import monotonic

import numpy as np
from nav2_msgs.srv import GetCostmap

from runtime12 import runtime10
from planner10 import NavSnapshot as FrozenSnapshot
from planning import PlanningError, Pose
from w266_map_contract import MapInfo, map_to_grid_xy

sys.path.insert(0, str(runtime10.W257 / "src"))
from w257_inventory import load_yaml
from w257_scene import CAM_H, CAM_W, SceneW257, camera_from_robot, slot_bin_box

DISTANCES = (1.95, 2.20, 2.45, 2.70, 2.95, 3.20, 3.45)
LATERAL = (-.65, -.36, -.16, 0, .16, .36, .65)
HEADING = (-.07, 0, .07)
FOOTPRINT = .22
CLEARANCE = .05
MIN_FIXED_DISTANCE = .32
MIN_ALTERNATE_DISTANCE = .25
IMAGE_MARGIN = 12
MAX_INCIDENCE = cos(pi / 3)
RULES = load_yaml("inventory_rules.yaml")["thresholds"]


@dataclass
class Grid:
    info: MapInfo
    data: object
    blocked: object

    def value(self, x, y):
        gx, gy = map_to_grid_xy(x, y, self.info)
        i, j = floor(gx / self.info.resolution), floor(gy / self.info.resolution)
        if 0 <= i < self.info.width and 0 <= j < self.info.height:
            return self.data[j, i]
        return None

    def clear(self, x, y, radius=FOOTPRINT + CLEARANCE):
        gx, gy = map_to_grid_xy(x, y, self.info)
        r = self.info.resolution
        if min(gx, gy, self.info.width * r - gx, self.info.height * r - gy) < radius:
            return False
        for j in range(floor((gy - radius) / r), min(self.info.height, floor((gy + radius) / r) + 1)):
            for i in range(floor((gx - radius) / r), min(self.info.width, floor((gx + radius) / r) + 1)):
                if self.blocked(self.data[j, i]):
                    dx = max(i * r - gx, gx - (i + 1) * r, 0)
                    dy = max(j * r - gy, gy - (j + 1) * r, 0)
                    if hypot(dx, dy) <= radius:
                        return False
        return True

    def ray_clear(self, start, end):
        # Stop short of the bay plane because the rack base is mapped at laser height.
        span = dist(start, end)
        count = max(0, ceil((span - .22) / (self.info.resolution * .5)))
        for step in range(count):
            fraction = step * self.info.resolution * .5 / span
            value = self.value(start[0] + fraction * (end[0] - start[0]),
                               start[1] + fraction * (end[1] - start[1]))
            if value is None or self.blocked(value):
                return False
        return True


class Snapshot(FrozenSnapshot):
    def __enter__(self):
        super().__enter__()
        try:
            self.static = Grid(self.info, np.asarray(self.grid.data).reshape(self.info.height, self.info.width),
                               lambda value: value != 0)
            self.cost_client = self.node.create_client(GetCostmap, "/global_costmap/get_costmap")
            if not self.cost_client.wait_for_service(timeout_sec=4):
                raise PlanningError("Nav2 global costmap service unavailable")
            self.refresh()
            return self
        except Exception:
            self.__exit__(None, None, None)
            raise

    def refresh(self):
        raw = self.result(self.cost_client.call_async(GetCostmap.Request()), timeout=5).map
        size, origin = raw.metadata, raw.metadata.origin
        q = origin.orientation
        if raw.header.frame_id != "map":
            raise PlanningError("Nav2 costmap does not use the map frame")
        info = MapInfo(size.size_x, size.size_y, size.resolution, origin.position.x, origin.position.y,
                       atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2)))
        data = np.asarray(raw.data).reshape(info.height, info.width)
        # 254 is lethal, 255 unknown. 253 at the center means inscribed collision.
        self.cost = Grid(info, data, lambda value: value >= 254)
        self.cost_time = monotonic()

    def check(self, pose):
        if not self.static.clear(*pose.xy()):
            return "static_footprint"
        value = self.cost.value(*pose.xy())
        if value is None or value >= 253 or not self.cost.clear(*pose.xy()):
            return "costmap_footprint"
        return None

    def document(self):
        def wire(grid):
            i = grid.info
            return {"origin": list(i.origin), "width": i.width, "height": i.height,
                    "resolution": i.resolution, "data": grid.data.ravel().tolist()}
        return {"map_id": self.version, "costmap_monotonic": self.cost_time,
                "occupancy_grid": wire(self.static), "global_costmap": wire(self.cost)}


def project(points, cam, intrinsic):
    dx = points[:, 0] - cam[0]
    dy = points[:, 1] - cam[1]
    depth = dx * cos(cam[3]) + dy * sin(cam[3])
    if min(depth) <= 0:
        return None
    right = dx * sin(cam[3]) - dy * cos(cam[3])
    pixels = np.stack((intrinsic[0, 2] + intrinsic[0, 0] * right / depth,
                       intrinsic[1, 2] - intrinsic[1, 1] * (points[:, 2] - cam[2]) / depth), axis=1)
    margin = min(pixels[:, 0].min(), CAM_W - pixels[:, 0].max(),
                 pixels[:, 1].min(), CAM_H - pixels[:, 1].max())
    return pixels, float(margin)


class Geometry:
    def __init__(self, resolved, scenario):
        self.scene = SceneW257(resolved, occluder_scenario=scenario)
        self.offset = tuple(float(resolved["map_offset"][k]) for k in ("x", "y"))
        self.bays = {sid: np.asarray(slot_bin_box(self.scene, row)) for sid, row in self.scene.slots.items()}
        # Model a nominal placard at each bay's geometry even when the current
        # scenario uses a bin there. Ground truth occupancy never selects the pose.
        self.markers = {}
        placard_half = min(p["marker_size_m"] for p in resolved["placards"]) / 2
        for row in resolved["slots"]:
            nx, ny, _ = row["front_normal_world"]
            x, y, z = row["placard_mount_world_m"]
            x, y = x + .0045 * nx, y + .0045 * ny
            rx, ry = -ny * placard_half, nx * placard_half
            self.markers[row["slot_id"]] = np.array([(x-rx, y-ry, z+placard_half), (x+rx, y+ry, z+placard_half),
                                                     (x+rx, y+ry, z-placard_half), (x-rx, y-ry, z-placard_half)])

    def world(self, pose):
        return pose.x - self.offset[0], pose.y - self.offset[1], pose.yaw

    def coverage(self, nav, pose, ids):
        cam = camera_from_robot(self.world(pose))
        scores = {}
        for sid in ids:
            row = self.scene.slots[sid]
            ref = row["reference_pose_world_m"]
            normal = row["front_normal_world"]
            horizontal = dist(ref[:2], cam[:2])
            facing = sum((cam[i] - ref[i]) * normal[i] for i in range(2)) / max(horizontal, .001)
            if facing < MAX_INCIDENCE or dist(ref, cam[:3]) > min(4.6, RULES["max_association_range_m"]):
                continue
            bay = project(self.bays[sid], cam, self.scene.K)
            marker = project(self.markers[sid], cam, self.scene.K)
            if bay is None or marker is None:
                continue
            pixels, margin = marker
            margin = min(margin, bay[1])
            side = min(dist(pixels[i], pixels[(i + 1) % 4]) for i in range(4))
            if margin < IMAGE_MARGIN or side < RULES["min_marker_side_px"]:
                continue
            # Use both ray/AABB structural visibility and live 2-D obstacle rays.
            end = tuple(ref[i] + self.offset[i] for i in range(2))
            start = tuple(cam[i] + self.offset[i] for i in range(2))
            if not (nav.static.ray_clear(start, end) and nav.cost.ray_clear(start, end)):
                continue
            visible = self.scene.slot_visible_fraction(sid, cam, n=3)
            if visible < RULES["min_visible_fraction"]:
                continue
            score = visible * (.5 + .5 * facing) * min(1, margin / 65) * min(1, side / 65)
            scores[sid] = {"opening_fraction": round(visible, 4), "image_margin_px": round(margin, 2),
                           "marker_side_px": round(side, 2), "incidence_cos": round(facing, 4),
                           "camera_distance_m": round(horizontal, 3), "quality": round(score, 5)}
        return scores

    def generate(self, nav, ids, fixed):
        slots = self.scene.slots
        groups = defaultdict(list)
        for sid in ids:
            groups[slots[sid]["rack_id"]].append(sid)
        accepted, decisions = defaultdict(list), []
        for rack, targets in sorted(groups.items()):
            openings = {s: slots[s]["reference_pose_world_m"][:2] for s in targets}
            normal = slots[targets[0]]["front_normal_world"][:2]
            tangent = (-normal[1], normal[0])
            middle = tuple(sum(p[i] for p in openings.values()) / len(openings) for i in range(2))
            anchors = {tuple(p) for p in openings.values()} | {middle}
            positions = set()
            observe = fixed[rack]["observe_s"]
            for (ax, ay) in sorted(anchors):
                for distance in DISTANCES:
                    for offset in LATERAL:
                        x = ax + normal[0] * distance + tangent[0] * offset
                        y = ay + normal[1] * distance + tangent[1] * offset
                        heading = atan2(ay - y, ax - x)
                        for change in HEADING:
                            positions.add((round(x + self.offset[0], 3), round(y + self.offset[1], 3),
                                           round((heading + change + pi) % (2 * pi) - pi, 5)))
            for idx, (x, y, yaw) in enumerate(sorted(positions)):
                pose = Pose(x, y, yaw)
                name = f"vp_{rack}_{idx:04d}"
                record = {"name": name, "target": rack, "map": [x, y], "world": list(self.world(pose)[:2]),
                          "yaw": yaw, "observe_s": observe,
                          "fixed_distance_m": round(dist(pose.xy(), fixed[rack]["map"]), 4)}
                reason = nav.check(pose)
                if not reason and record["fixed_distance_m"] < MIN_FIXED_DISTANCE:
                    reason = "historical_pose_proximity"
                scores = self.coverage(nav, pose, targets) if not reason else {}
                if scores:
                    record.update(slots=sorted(scores), coverage=scores)
                    accepted[rack].append(record)
                else:
                    record["reject"] = reason or "insufficient_camera_coverage"
                decisions.append(record)
        return accepted, decisions

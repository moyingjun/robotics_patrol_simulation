"""W2.68 extension of the existing run-scoped C6 obstacle agent."""
import base64
from datetime import datetime
import json
import math
import re
import subprocess
import sys
from pathlib import Path

try:
    from modules.patrol_integration.integration.host import c6_obstacle_agent as c6
except ImportError:
    import c6_obstacle_agent as c6

c6.MODEL = c6.ARTIFACTS / "warehouse_scenarios/assets/obstacle.sdf"
HALF = 0.15


def read(path):
    try:
        return json.loads(path.read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return {}


def transport(*args, timeout=5):
    try:
        result = subprocess.run(["gz", *args], text=True, capture_output=True, timeout=timeout)
        return result.stdout if result.returncode == 0 else ""
    except (OSError, subprocess.TimeoutExpired):
        return ""


def model_position(text, entity):
    name = re.escape(entity)
    match = re.search(r'name:\s*"' + name + r'"\s+id:\s*\d+\s+position\s*\{([^}]*)\}', text)
    if not match:
        return None
    values = dict(re.findall(r'([xyz]):\s*([-+0-9.eE]+)', match[1]))
    xyz = [float(values.get(key, "0")) for key in "xyz"]
    return xyz if all(map(math.isfinite, xyz)) else None


def near_hits(points, center):
    limit = HALF + 0.08
    return sum(abs(point[0] / 1000 - center[0]) <= limit and
               abs(point[1] / 1000 - center[1]) <= limit for point in points)


def lethal_cells(row, center):
    if row.get("frame_id") != "map":
        return 0
    try:
        base_x, base_y, yaw = row["origin"]
        size, width, height = row["resolution_m"], row["width"], row["height"]
        if abs(yaw) > 1e-6 or size <= 0:
            return 0
        cells = base64.b64decode(row["cells_b64"], validate=True)
        if len(cells) != width * height:
            return 0
        xx, yy = (center[0] - base_x) / size, (center[1] - base_y) / size
        span = (HALF + 0.08) / size
        return sum(cells[y * width + x] == 254
                   for y in range(max(0, math.floor(yy - span)), min(height, math.ceil(yy + span)))
                   for x in range(max(0, math.floor(xx - span)), min(width, math.ceil(xx + span))))
    except (ValueError, KeyError, TypeError):
        return 0


class Agent(c6.ObstacleAgent):
    def __init__(self, run):
        self.instances = {}
        self.command_requested_at = None
        super().__init__(run)

    def record(self, event, **fields):
        if self.command_requested_at is not None:
            fields.setdefault("requested_at", self.command_requested_at)
        super().record(event, **fields)

    def atomic(self, payload):
        self.instances[self.entity] = dict(payload)
        payload["instances"] = [
            {key: value for key, value in row.items() if key != "instances"}
            for row in self.instances.values() if row.get("active")
        ]
        super().atomic(payload)

    def poll(self):
        request = read(self.cmd_path)
        self.command_requested_at = request.get("requested_at")
        entity = request.get("entity")
        if entity in ("c6_dynamic_obstacle", "c6_dynamic_obstacle_2", "c6_dynamic_obstacle_3") and entity != self.entity:
            self.instances[self.entity] = dict(self.last or {})
            self.entity = entity
            self.last = self.instances.get(entity, {})
            self.active = bool(self.last.get("active"))
        super().poll()
        self.poll_perception()

    def read_model(self):
        data = transport("topic", "-e", "-t", "/world/default/pose/info", "-n", "1")
        return bool(data.strip()), model_position(data, self.entity)

    def service(self, operation, request_type, request):
        data = transport("service", "-s", f"/world/default/{operation}",
                         "--reqtype", f"gz.msgs.{request_type}", "--reptype", "gz.msgs.Boolean",
                         "--timeout", "3000", "--req", request)
        return bool(re.search(r"(?m)^data:\s*true\s*$", data.strip()))

    def spawn(self, pose_map, yaw):
        try:
            if not (isinstance(pose_map, (list, tuple)) and len(pose_map) == 2):
                raise ValueError("pose_map must be [x, y]")
            px, py = float(pose_map[0]), float(pose_map[1])
            if not (math.isfinite(px) and math.isfinite(py)):
                raise ValueError("non-finite pose_map")
        except (TypeError, ValueError) as error:
            self.record("spawn_failed", entity=self.entity, error=str(error))
            self.publish({"status": "SPAWN_FAILED", "active": False, "error": str(error)})
            return
        wx, wy = px - c6.MAP_OFFSET[0], py - c6.MAP_OFFSET[1]
        before = read(self.out / "costmap_global.json")
        self.publish({"status": "SPAWNING", "pose_map": [px, py]})
        entity = json.dumps(self.entity)
        sdf_path = json.dumps(str(c6.MODEL), ensure_ascii=False)
        request = f"name: {entity} sdf_filename: {sdf_path} pose: {{position: {{x:{wx} y:{wy}}}}}"
        accepted = self.service("create", "EntityFactory", request)
        _, xyz = self.read_model()
        confirmed = xyz is not None and math.dist(xyz, [wx, wy, 0]) < 0.035
        self.active = accepted or xyz is not None
        status = "ACTIVE" if confirmed else "SPAWN_UNVERIFIED" if self.active else "SPAWN_FAILED"
        self.record("obstacle_spawned" if confirmed else status.lower(), entity=self.entity,
                    service_ack=accepted, pose_confirmed=confirmed)
        actual = [xyz[0] + c6.MAP_OFFSET[0], xyz[1] + c6.MAP_OFFSET[1]] if confirmed else None
        self.publish({"status": status, "pose_map": actual, "pose_world": xyz,
                      "pose_confirmed": confirmed, "spawned_at": c6.wall(),
                      "costmap_before": lethal_cells(before, actual) if confirmed else None})

    def remove(self, reason="operator"):
        prev = dict(self.last or {})
        self.publish({"status": "REMOVING"})
        accepted = self.service("remove", "Entity", f"name: {json.dumps(self.entity)} type: 2")
        sampled, xyz = self.read_model()
        verified = sampled and xyz is None
        self.active = not verified
        self.record("obstacle_removed" if verified else "remove_unverified",
                    service_ack=accepted, verified_absent=verified)
        self.publish({"status": "REMOVED" if verified else "REMOVE_FAILED",
                      "verified_absent": verified,
                      "removed_at": c6.wall() if verified else None,
                      "removed_pose_map": prev.get("pose_map") if verified else None,
                      "costmap_before": prev.get("costmap_before") if verified else None,
                      "costmap_cleared": False if verified else None})

    def fresh(self, name, since=None):
        row = read(self.out / f"{name}.json")
        try:
            received = row["receive_time"]
            timestamp = (float(received) if type(received) in (int, float)
                         else datetime.fromisoformat(received).timestamp())
            cutoff = self.last["spawned_at"] if since is None else since
            if row.get("run_id") == self.run.name and timestamp > cutoff:
                return row
        except (ValueError, KeyError, TypeError):
            pass
        return {}

    def poll_perception(self):
        if self.active and self.last.get("pose_confirmed"):
            center = self.last["pose_map"]
            scan = self.fresh("scan")
            cost = self.fresh("costmap_global")
            fields = {}
            if not self.last.get("lidar_confirmed") and near_hits(scan.get("points", []), center) >= 2:
                fields.update(lidar_confirmed=True, scan_sequence=scan["sequence"])
            count = lethal_cells(cost, center)
            if not self.last.get("costmap_confirmed") and count > (self.last["costmap_before"] or 0):
                fields.update(costmap_confirmed=True, costmap_sequence=cost["sequence"], lethal_cells=count)
            if fields:
                self.record("perception_confirmed", **fields)
                self.publish({**self.last, **fields, "timeline": self.timeline[-10:]})
            return
        if (not self.active and self.last and self.last.get("verified_absent")
                and not self.last.get("costmap_cleared")
                and self.last.get("removed_pose_map") and self.last.get("removed_at")):
            cost = self.fresh("costmap_global", since=self.last["removed_at"])
            if cost:
                count = lethal_cells(cost, self.last["removed_pose_map"])
                baseline = self.last.get("costmap_before") or 0
                if count <= baseline:
                    fields = {"costmap_cleared": True,
                              "costmap_cleared_sequence": cost.get("sequence"),
                              "lethal_cells_after_remove": count}
                    self.record("costmap_cleared", **fields)
                    self.publish({**self.last, **fields, "timeline": self.timeline[-10:]})


if __name__ == "__main__":
    raise SystemExit(Agent(Path(sys.argv[1]).resolve()).run_loop())

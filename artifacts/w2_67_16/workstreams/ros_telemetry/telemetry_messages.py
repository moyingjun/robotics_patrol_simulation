"""ROS message to JSON payload conversions for C6."""
from array import array
from base64 import b64encode
from math import atan2, cos, floor, hypot, isfinite, isnan, sin
import zlib


def stamp_ns(stamp):
    return stamp.sec * 1_000_000_000 + stamp.nanosec


def header(message):
    return {"frame_id": message.header.frame_id, "stamp_ns": stamp_ns(message.header.stamp)}


def finite(number):
    return number if isfinite(number) else None


def xyz(v):
    return {axis: finite(getattr(v, axis)) for axis in ("x", "y", "z")}


def quaternion(q):
    return {**xyz(q), "w": finite(q.w)}


def yaw(q):
    norm = hypot(q.x, q.y, q.z, q.w)
    if not isfinite(norm) or norm == 0:
        raise ValueError("invalid orientation quaternion")
    x, y, z, w = (value / norm for value in (q.x, q.y, q.z, q.w))
    return atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


def pose(p):
    return {"position": xyz(p.position), "orientation": quaternion(p.orientation)}


def pose_covariance(p):
    return {"pose": pose(p.pose), "covariance": [finite(v) for v in p.covariance]}


def twist(t):
    return {"linear": xyz(t.linear), "angular": xyz(t.angular)}


def odometry(m):
    return {"child_frame_id": m.child_frame_id, **pose_covariance(m.pose),
            "twist": twist(m.twist.twist), "twist_covariance": [finite(v) for v in m.twist.covariance]}


def scan(m):
    def measurements(values):
        special = {"nan": [], "positive_infinity": [], "negative_infinity": []}
        result = []
        for index, value in enumerate(values):
            result.append(finite(value))
            if not isfinite(value):
                label = "nan" if isnan(value) else "positive_infinity" if value > 0 else "negative_infinity"
                special[label].append(index)
        return result, {key: indices for key, indices in special.items() if indices}

    ranges, range_special = measurements(m.ranges)
    intensities, intensity_special = measurements(m.intensities)
    return {
        **{key: finite(getattr(m, key)) for key in (
            "angle_min", "angle_max", "angle_increment", "time_increment", "scan_time", "range_min", "range_max"
        )},
        "ranges": ranges, "range_special": range_special,
        "intensities": intensities, "intensity_special": intensity_special,
    }


def path(m):
    return {"poses": [{**header(item), **pose(item.pose)} for item in m.poses]}


def transform(t):
    return {**header(t), "child_frame_id": t.child_frame_id,
            "translation": xyz(t.transform.translation), "rotation": quaternion(t.transform.rotation)}


def grid(m, raw=False):
    meta = m.metadata if raw else m.info
    width, height = (meta.size_x, meta.size_y) if raw else (meta.width, meta.height)
    if len(m.data) != width * height or not isfinite(meta.resolution) or meta.resolution <= 0:
        raise ValueError("invalid grid dimensions or resolution")
    origin = pose(meta.origin)
    if None in origin["position"].values():
        raise ValueError("invalid grid origin")
    cells = m.data.tobytes() if isinstance(m.data, array) else array("B" if raw else "b", m.data).tobytes()
    payload = {
        "origin": origin, "origin_yaw": yaw(meta.origin.orientation),
        "resolution": meta.resolution, "width": width, "height": height,
        "map_load_stamp_ns": stamp_ns(meta.map_load_time),
        "encoding": "zlib+base64", "cell_type": "uint8" if raw else "int8",
        "data": b64encode(zlib.compress(cells, level=1)).decode("ascii"),
    }
    if raw:
        payload.update(layer=meta.layer, update_stamp_ns=stamp_ns(meta.update_time))
    return payload


def grid_cell_center(grid_payload, column, row):
    """Return the cell center in the grid header frame (meters)."""
    if not (0 <= column < grid_payload["width"] and 0 <= row < grid_payload["height"]):
        raise ValueError("grid cell is outside the map")
    origin = grid_payload["origin"]["position"]
    resolution, angle = grid_payload["resolution"], grid_payload["origin_yaw"]
    x, y = (column + 0.5) * resolution, (row + 0.5) * resolution
    return origin["x"] + cos(angle) * x - sin(angle) * y, origin["y"] + sin(angle) * x + cos(angle) * y


def grid_world_to_cell(grid_payload, x, y):
    """Return (column, row) for a point in the grid header frame, or None outside."""
    origin = grid_payload["origin"]["position"]
    resolution, angle = grid_payload["resolution"], grid_payload["origin_yaw"]
    dx, dy = x - origin["x"], y - origin["y"]
    column = floor((cos(angle) * dx + sin(angle) * dy) / resolution)
    row = floor((-sin(angle) * dx + cos(angle) * dy) / resolution)
    if 0 <= column < grid_payload["width"] and 0 <= row < grid_payload["height"]:
        return column, row
    return None


def lifecycle(m):
    return {key: {"id": getattr(m, key).id, "label": getattr(m, key).label}
            for key in ("transition", "start_state", "goal_state")}


def action_status(m):
    return {"goals": [{"goal_id": bytes(row.goal_info.goal_id.uuid).hex(),
                       "accepted_stamp_ns": stamp_ns(row.goal_info.stamp), "status": row.status}
                      for row in m.status_list]}


def collision_status(m):
    return {"action_type": m.action_type, "polygon_name": m.polygon_name}


SCAN = "sensor_msgs/msg/LaserScan"
ODOM = "nav_msgs/msg/Odometry"
TF = "tf2_msgs/msg/TFMessage"
PATH = "nav_msgs/msg/Path"
GRID = "nav_msgs/msg/OccupancyGrid"
COSTMAP = "nav2_msgs/msg/Costmap"
TWIST = "geometry_msgs/msg/Twist"
TWIST_STAMPED = "geometry_msgs/msg/TwistStamped"
POSE = "geometry_msgs/msg/PoseWithCovarianceStamped"
TRANSITION = "lifecycle_msgs/msg/TransitionEvent"
STATUS = "action_msgs/msg/GoalStatusArray"
COLLISION = "nav2_msgs/msg/CollisionMonitorState"

CONVERTERS = {
    SCAN: scan, ODOM: odometry, TF: lambda m: {"transforms": [transform(t) for t in m.transforms]},
    PATH: path, GRID: grid, COSTMAP: lambda m: grid(m, raw=True),
    TWIST: twist, TWIST_STAMPED: lambda m: twist(m.twist),
    POSE: lambda m: pose_covariance(m.pose), TRANSITION: lifecycle, STATUS: action_status,
    COLLISION: collision_status,
}

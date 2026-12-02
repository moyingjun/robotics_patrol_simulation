"""Read advancing Gazebo model poses from the current run's independent GT stream."""
import json
import math
import os


def decode_sample(row):
    at = row["monotonic"]
    xyz, rotation = row["xyz"], row["q"]
    position = {key: xyz[key] for key in "xyz"}
    quaternion = {"q" + key: rotation[key] for key in "xyzw"}
    if not all(type(value) in (int, float) and math.isfinite(value)
               for value in (at, *position.values(), *quaternion.values())):
        raise ValueError("nonfinite Gazebo sample")
    norm = math.hypot(*quaternion.values())
    if not math.isfinite(norm) or norm == 0:
        raise ValueError("invalid Gazebo quaternion")
    qx, qy, qz, qw = (value / norm for value in quaternion.values())
    stamp = row["stamp"]
    sec, nsec = stamp.get("sec", 0), stamp.get("nsec", 0)
    if type(sec) is str and sec.isdecimal():
        sec = int(sec)
    if type(sec) is not int or type(nsec) is not int or sec < 0 or not 0 <= nsec < 10**9:
        raise ValueError("invalid Gazebo timestamp")
    yaw = math.atan2(2 * (qw * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz))
    return at, (sec, nsec), {**position, **quaternion, "yaw_rad": yaw}


class GazeboPoseTail:
    def __init__(self, run):
        self.path = run / "gt.jsonl"
        self.offset = 0
        self.identity = None
        self.last_at = -math.inf
        self.last_stamp = (-1, -1)

    def samples(self, now, max_age):
        try:
            with self.path.open("rb") as stream:
                info = os.fstat(stream.fileno())
                identity = (info.st_dev, info.st_ino)
                if self.identity is None:
                    self.identity = identity
                if identity != self.identity or info.st_size < self.offset:
                    raise RuntimeError("current run's Gazebo truth stream was replaced or truncated")
                stream.seek(self.offset)
                raw = stream.read(64 * 1024)
        except FileNotFoundError:
            return
        complete, end, _ = raw.rpartition(b"\n")
        if not end:
            return
        self.offset += len(complete) + 1
        for line in complete.splitlines():
            try:
                at, stamp, pose = decode_sample(json.loads(line))
            except (ValueError, TypeError, KeyError, AttributeError, OverflowError):
                continue
            if at <= self.last_at or stamp <= self.last_stamp or at > now:
                continue
            self.last_at, self.last_stamp = at, stamp
            if now - at <= max_age:
                yield at, pose

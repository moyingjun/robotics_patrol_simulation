"""C6 dynamic-obstacle demo agent (runtime spawn/remove, no World edit).

Runs inside the isolated namespace beside the frozen stack.  It reads the
request file written by the host workbench

    <run>/control/c6_obstacle_cmd.json
      {"op": "spawn"|"remove", "entity": "...", "pose_map": [x, y],
       "yaw": 0.0, "requested_at": <wall>}

and performs the W2.59 method exactly:

    ros2 run ros_gz_sim create -world default -file <W2.59 model.sdf>
        -name <entity> -x .. -y .. -z 0.0 -Y ..
    gz service -s /world/default/remove (fallback: set_pose z=-5)

The W2.59 model is read-only reused; the World SDF and maps are never touched.
Progress and timings are written atomically to <run>/telemetry/obstacle_demo.json
for the page's freshness-checked obstacle layer.
"""
from __future__ import annotations

import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

HERE = Path(__file__).resolve().parent
ARTIFACTS = HERE.parents[2]
MODEL = ARTIFACTS / "w2_59_dynamic_obstacle/models/w259_pallet_stack/model.sdf"
MAP_OFFSET = (2.6, 0.0)          # world = map - offset  (W2.57/C5 datum)
WORLD = "default"
SCHEMA = "w26715.c6.obstacle.1"


def wall():
    return time.time()


class ObstacleAgent:
    def __init__(self, run: Path):
        self.run = run
        self.out = run / "telemetry"
        self.out.mkdir(parents=True, exist_ok=True)
        self.cmd_path = run / "control/c6_obstacle_cmd.json"
        self.finalize = run / "control/finalize"
        self.state_path = self.out / "obstacle_demo.json"
        self.entity = "c6_dynamic_obstacle"
        self.active = False
        self.seen = None
        self.timeline = []
        self.last = None
        self.publish({"status": "IDLE", "active": False,
                      "note": "no obstacle request yet"})

    def atomic(self, payload):
        temp = self.state_path.with_name(".obstacle_demo.json.tmp")
        temp.write_text(json.dumps(payload, ensure_ascii=False), encoding="utf-8")
        os.replace(temp, self.state_path)

    def publish(self, extra):
        payload = {
            "schema": SCHEMA, "source": "LIVE", "run_id": self.run.name,
            "active": self.active, "entity": self.entity,
            "model": str(MODEL), "map_offset": list(MAP_OFFSET),
            "world": WORLD, "updated_at": wall(),
            "timeline": self.timeline[-10:], **extra,
        }
        self.atomic(payload)
        self.last = payload

    def record(self, event, **fields):
        self.timeline.append({"event": event, "wall": wall(), **fields})

    # ------------------------------------------------------------- spawn ----
    def spawn(self, pose_map, yaw):
        wx = float(pose_map[0]) - MAP_OFFSET[0]
        wy = float(pose_map[1]) - MAP_OFFSET[1]
        cmd = ["ros2", "run", "ros_gz_sim", "create", "-world", WORLD,
               "-file", str(MODEL), "-name", self.entity,
               "-x", f"{wx:.3f}", "-y", f"{wy:.3f}", "-z", "0.000",
               "-Y", f"{float(yaw):.4f}"]
        self.record("spawn_request", entity=self.entity, map_pose=list(pose_map),
                    world_pose=[round(wx, 3), round(wy, 3)], cmd=cmd)
        self.publish({"status": "SPAWNING", "active": False,
                      "pose_map": list(pose_map), "pose_world": [wx, wy],
                      "requested_at": wall()})
        last = None
        started = wall()
        for attempt in (1, 2):
            try:
                proc = subprocess.run(cmd, capture_output=True, text=True, timeout=40,
                                      env=os.environ.copy())
                out = ((proc.stdout or "") + (proc.stderr or "")).strip()
                last = {"rc": proc.returncode, "output": out[-800:]}
                bad = any(token in out.lower() for token in
                          ("failed", "unable", "not found", "does not exist"))
                if proc.returncode == 0 and not bad:
                    break
            except Exception as error:                       # noqa: BLE001
                last = {"rc": None, "output": f"{type(error).__name__}: {error}"}
            time.sleep(2.0)
        ok = bool(last and last.get("rc") == 0 and not any(
            token in (last.get("output") or "").lower()
            for token in ("failed", "unable", "not found", "does not exist")))
        if ok:
            self.active = True
        self.record("obstacle_spawned" if ok else "spawn_failed",
                    entity=self.entity, duration_s=round(wall() - started, 2), **(last or {}))
        self.publish({"status": "ACTIVE" if ok else "SPAWN_FAILED", "active": self.active,
                      "pose_map": list(pose_map), "pose_world": [wx, wy],
                      "spawn_duration_s": round(wall() - started, 2), "result": last})

    # ------------------------------------------------------------ remove ----
    def remove(self, reason="operator"):
        req = f'name: "{self.entity}", type: 2'
        cmd = ["gz", "service", "-s", f"/world/{WORLD}/remove",
               "--reqtype", "gz.msgs.Entity", "--reptype", "gz.msgs.Boolean",
               "--timeout", "5000", "--req", req]
        self.record("remove_request", reason=reason, cmd=cmd)
        self.publish({"status": "REMOVING", "active": self.active, "reason": reason})
        last = None
        ok = False
        method = "delete"
        started = wall()
        for attempt in (1, 2, 3):
            try:
                proc = subprocess.run(cmd, capture_output=True, text=True, timeout=20,
                                      env=os.environ.copy())
                out = ((proc.stdout or "") + (proc.stderr or "")).strip()
                last = {"rc": proc.returncode, "output": out[-600:]}
                if proc.returncode == 0 and ("data: true" in out.lower()
                                             or "success: true" in out.lower()):
                    ok = True
                    break
            except Exception as error:                       # noqa: BLE001
                last = {"rc": None, "output": f"{type(error).__name__}: {error}"}
            time.sleep(1.0)
        if not ok and self.last and self.last.get("pose_world"):
            wx, wy = self.last["pose_world"]
            req2 = f'name: "{self.entity}", position: {{x: {wx:.3f}, y: {wy:.3f}, z: -5.0}}'
            cmd2 = ["gz", "service", "-s", f"/world/{WORLD}/set_pose",
                    "--reqtype", "gz.msgs.Pose", "--reptype", "gz.msgs.Boolean",
                    "--timeout", "5000", "--req", req2]
            try:
                proc = subprocess.run(cmd2, capture_output=True, text=True, timeout=20,
                                      env=os.environ.copy())
                out = ((proc.stdout or "") + (proc.stderr or "")).strip()
                if proc.returncode == 0 and ("data: true" in out.lower()
                                             or "success: true" in out.lower()):
                    ok = True
                    method = "teleport_out_fallback"
                    last = {"rc": proc.returncode, "output": out[-600:]}
            except Exception as error:                       # noqa: BLE001
                last = {"rc": None, "output": f"{type(error).__name__}: {error}"}
        if ok:
            self.active = False
        self.record("obstacle_removed" if ok else "remove_failed",
                    method=method, duration_s=round(wall() - started, 2), **(last or {}))
        self.publish({"status": "REMOVED" if ok else "REMOVE_FAILED",
                      "active": self.active, "method": method,
                      "remove_duration_s": round(wall() - started, 2), "result": last})

    # -------------------------------------------------------------- loop ----
    def poll(self):
        if not self.cmd_path.is_file():
            return
        try:
            stat = self.cmd_path.stat()
            signature = (stat.st_mtime_ns, stat.st_size)
        except OSError:
            return
        if signature == self.seen:
            return
        self.seen = signature
        try:
            request = json.loads(self.cmd_path.read_text(encoding="utf-8"))
        except (OSError, ValueError):
            return
        op = request.get("op")
        entity = str(request.get("entity") or self.entity)
        if entity != self.entity:
            self.entity = entity
        pose_map = request.get("pose_map") or [0.0, 0.0]
        yaw = float(request.get("yaw") or 0.0)
        if op == "spawn" and not self.active:
            self.spawn(pose_map, yaw)
        elif op == "spawn" and self.active:
            self.record("spawn_ignored_active", request=request)
            self.publish({"status": "ACTIVE", "active": True,
                          "note": "obstacle already active"})
        elif op == "remove":
            if self.active:
                self.remove(str(request.get("reason") or "operator"))
            else:
                self.record("remove_ignored_inactive")
                self.publish({"status": "IDLE", "active": False,
                              "note": "no active obstacle"})

    def run_loop(self):
        while True:
            if self.finalize.is_file():
                return 0
            try:
                self.poll()
            except Exception as error:                       # noqa: BLE001
                self.record("agent_error", error=f"{type(error).__name__}: {error}")
                self.publish({"status": "ERROR", "active": self.active,
                              "error": f"{type(error).__name__}: {error}"})
            time.sleep(0.25)


def main(run_dir):
    run = Path(run_dir).resolve()
    if not MODEL.is_file():
        raise SystemExit(f"W2.59 obstacle model missing: {MODEL}")
    agent = ObstacleAgent(run)
    return agent.run_loop()


if __name__ == "__main__":
    signal.signal(signal.SIGTERM, lambda *_: sys.exit(0))
    raise SystemExit(main(sys.argv[1]))

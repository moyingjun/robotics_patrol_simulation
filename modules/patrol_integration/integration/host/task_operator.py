"""B adapter: preview later task legs in the existing operator's single executor.

The inherited Phase A draft/preview/confirm, UUID admission, physical completion
and STOP code remain the execution path. route_only cannot dispatch a goal and
never creates a confirmable plan for a hypothetical future start pose.
"""
from dataclasses import asdict
import json
from math import dist, pi, remainder
from pathlib import Path
import socketserver
import sys
from threading import Thread

HERE = Path(__file__).resolve().parent
PHASE_A = HERE.parents[2] / "navigation_preview"
sys.path.insert(0, str(PHASE_A))
import operator_service as original

ROUTE_ONLY_TIMEOUT = 50.0  # The B host waits up to 55 seconds for each route leg.
DEFAULT_TIMEOUT = 28.0


class TaskWorkbench(original.Workbench):
    def process(self, body):
        if body.get("op") != "route_only":
            return super().process(body)
        if (body.get("run_id") != self.run.name or self.latched()
                or self.active or self.pending):
            raise original.RequestError("当前不能计算任务路线，请等待停稳或检查 STOP。")
        anchor = self.require_ready()
        version = self.nav.version
        if body.get("map_version") != version:
            raise original.RequestError("地图已变化，请重新预览。")
        raw = body.get("start") or asdict(anchor)
        if set(raw) != {"x", "y", "yaw"} or not all(original.valid_number(v) for v in raw.values()):
            raise original.RequestError("路线起点无效。")
        start = original.Pose(**raw)
        target = body.get("target") or {}
        self.nav.refresh()
        observation = None
        plan = None
        if target.get("kind") == "inspection":
            acceptable = {row["id"] for row in [*self.nav.catalog["racks"], *self.nav.catalog["slots"]]}
            if target.get("id") not in acceptable:
                raise original.RequestError("没有找到所选货架或货位。")
            if body.get("prepare_first"):
                # The inherited preview already selects and checks an observation
                # pose. Reusing it avoids planning this same first visit twice.
                draft = self.set_draft({"target": target})
                plan = self.preview({"revision": draft["revision"]})["plan"]
                goal, path, observation = original.Pose(**plan["goal_pose"]), plan["path"], plan["observation"]
            else:
                goal, path, observation = self.nav.observation(start, target["id"])
        elif target.get("kind") == "point":
            if not all(original.valid_number(target.get(k)) for k in ("x", "y", "yaw")):
                raise original.RequestError("路线终点无效。")
            goal = original.Pose(target["x"], target["y"], target["yaw"])
            if self.nav.check(goal):
                raise original.RequestError("终点靠近障碍、未知区或地图边界。")
            path = None
        else:
            raise original.RequestError("路线目标无效。")
        already = (dist(start.xy(), goal.xy()) <= .12
                   and abs(remainder(goal.yaw - start.yaw, 2*pi)) <= .15)
        if body.get("prepare_first") and not already and plan is None:
            # This is the real first-leg receipt; later previews leave it intact.
            draft = self.set_draft({"target": target})
            plan = self.preview({"revision": draft["revision"]})["plan"]
            goal, path, observation = original.Pose(**plan["goal_pose"]), plan["path"], plan["observation"]
        elif already:
            path = [start.xy()]
        elif path is None:
            path = self.nav.route(start, goal)
        current = self.current_review_inputs()
        if (self.latched() or version != self.nav.version
                or not self.near_anchor(current, asdict(anchor))):
            raise original.RequestError("现场条件已变化，请重新预览。")
        amount = original.length(path)
        leg = {"start_pose": asdict(start), "goal_pose": asdict(goal),
               "path": path, "length_m": amount,
               "eta_s": round(amount/.18 + abs(remainder(goal.yaw-start.yaw, 2*pi))/.45),
               "observation": observation, "map_version": version,
               "planner": "already_at_target" if already else "nav2_compute_path_to_pose",
               "already_at_target": already, "status": "CALCULATED"}
        self.event("task_route_preview", hypothetical_start=not body.get("prepare_first"),
                   length_m=amount, map_version=version)
        return {"ok": True, "leg": leg, "first_plan": plan}


def serve(nav):
    bench = TaskWorkbench(nav)

    class Handler(socketserver.StreamRequestHandler):
        def handle(self):
            try:
                request = json.loads(self.rfile.readline(8192))
                if not isinstance(request, dict):
                    return
                op = request.get("op")
                if op == "stop" and request.get("run_id") == bench.run.name:
                    token, first = original.request_stop(bench.run, bench.meta)
                    response = {"ok": True, "request_id": token, "new": first}
                else:
                    result = original.Future()
                    bench.waiting.put((request, result))
                    timeout = ROUTE_ONLY_TIMEOUT if op == "route_only" else DEFAULT_TIMEOUT
                    response = result.result(timeout=timeout)
                self.wfile.write((json.dumps(response, ensure_ascii=False) + "\n").encode())
            except (OSError, ValueError, TimeoutError):
                return

    with socketserver.ThreadingUnixStreamServer(str(nav.run / "operator.sock"), Handler) as server:
        server.daemon_threads = True
        Thread(target=server.serve_forever, daemon=True).start()
        try:
            bench.run_loop()
        except KeyboardInterrupt:
            pass
        finally:
            server.shutdown()
            bench.log.close()


if __name__ == "__main__":
    with original.LiveNav() as navigator:
        serve(navigator)

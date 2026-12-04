"""Validate every submitted and executed Frontier path against a changing live map."""
from dataclasses import asdict
import gzip
import hashlib
import json
from math import ceil, cos, dist, sin
from pathlib import Path
import sys
from time import monotonic

import numpy as np
from action_msgs.msg import GoalStatus
from nav_msgs.msg import Path as RosPath
from nav2_msgs.action import NavigateToPose
from unique_identifier_msgs.msg import UUID

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "control_validation"))
from frontier_live import Explorer, Grid, MapInfo, Pose, goals, motion, start_goal, update_goal, yaw
from frontier_live import compute_map_id, length, NoPath, PlanningError

FOOTPRINT = .22
CLEARANCE = .05


def swept(path, grid, cost=None):
    if not path:
        return False
    resolution = min(grid.info.resolution, cost.info.resolution) if cost else grid.info.resolution
    spacing = resolution / 2
    # Expand by half the sample spacing to enclose the continuous swept disk.
    radius = FOOTPRINT + CLEARANCE + spacing / 2
    segments = zip(path, path[1:]) if len(path)>1 else [(path[0], path[0])]
    for start, end in segments:
        count = max(1, ceil(dist(start, end)/spacing))
        for index in range(count+1):
            fraction = index/count
            x, y = (a+(b-a)*fraction for a, b in zip(start, end))
            if not grid.clear(x, y, radius):
                return False
            if cost:
                value = cost.value(x, y)
                if value is None or value >= 253 or not cost.clear(x, y, radius):
                    return False
    return True


class DynamicExplorer(Explorer):
    def __enter__(self):
        self.map_record = None
        self.live_grid = None
        self.plan_frame = None
        self.path_sequence = 0
        self.map_at = 0.0
        self.did_replan = False
        self.stop_in_transit = len(sys.argv)>2 and sys.argv[2]=="stop"
        super().__enter__()
        self.node.create_subscription(RosPath, "/plan", self.receive_plan, 10)
        return self

    def receive(self, grid):
        super().receive(grid)
        if grid.header.frame_id != "map":
            return
        geometry = grid.info
        if not geometry.width or not geometry.height or len(grid.data)!=geometry.width*geometry.height:
            return
        info = MapInfo(geometry.width, geometry.height, geometry.resolution, geometry.origin.position.x,
                       geometry.origin.position.y, yaw(geometry.origin.orientation))
        version = compute_map_id(info, grid.data)
        data = np.asarray(grid.data).reshape(info.height, info.width)
        changed = not self.map_record or version != self.map_record["map_id"]
        row = {"map_id": version, "sequence": self.grid_sequence, "known": int(np.count_nonzero(data>=0)),
               "unknown": int(np.count_nonzero(data<0)), "free": int(np.count_nonzero(data==0)),
               "stamp_ns": grid.header.stamp.sec*10**9+grid.header.stamp.nanosec, "changed": changed}
        if changed:
            self.live_grid = Grid(info, data, lambda value:value!=0)
            filename = f"map-live-{self.grid_sequence:04}.json.gz"
            with gzip.open(self.run / filename, "wt", encoding="utf-8") as output:
                json.dump({**row, "origin": list(info.origin), "width": info.width, "height": info.height,
                           "resolution": info.resolution, "data": data.ravel().tolist()}, output)
            row["file"] = filename
        self.map_record = row
        self.map_at = monotonic()
        self.log("map_publication", **row)

    def receive_plan(self, message):
        if message.header.frame_id != "map":
            return
        self.path_sequence += 1
        points = [(p.pose.position.x,p.pose.position.y) for p in message.poses]
        version = hashlib.sha256(json.dumps(points).encode()).hexdigest()
        self.plan_frame = (self.path_sequence, version, points, monotonic())

    def permit(self, uid, valid, path_version=None):
        path = self.run / "route-permit.json"
        temp = path.with_suffix(".tmp")
        payload = {"run_id": self.run.name, "uuid": uid, "valid": bool(valid), "path_version": path_version,
                   "map_id": self.map_record["map_id"], "monotonic": monotonic()}
        temp.write_text(json.dumps(payload))
        temp.replace(path)

    def approved_path(self, source, goal):
        route = self.leg(source, goal)
        if not swept([source.xy(), *route, goal.xy()], self.live_grid):
            raise NoPath("slam_grid_swept_footprint")
        if not swept([source.xy(), *route, goal.xy()], self.live_grid, self.cost):
            raise NoPath("costmap_swept_footprint")
        return route

    def execute_leg(self, goal, preview, name, may_replan=True):
        self.await_rest()
        self.snapshot("dispatch-"+str(self.path_sequence))
        current = self.pose()
        if current is None or not swept([current.xy(), *preview, goal.xy()], self.live_grid, self.cost):
            self.log("dispatch_rejected", name=name, map=self.map_record, reason="route_revalidation")
            return False, "rejected"
        observed_at_arm = self.path_sequence
        seen_map = dict(self.map_record)
        message = NavigateToPose.Goal(pose=self.stamped(goal), behavior_tree=str(HERE / "route.xml"))

        def arm_and_send(uid):
            denial = motion(self.run, {"op":"nav_arm","run_id":self.run.name,
                                      "action":"/navigate_to_pose","uuid":uid.hex})
            if not denial.get("ok"):
                raise PlanningError(f"motion lease rejected: {denial}")
            self.log("dispatch", uuid=uid.hex, name=name, map=seen_map, target=asdict(goal), preview=preview)
            return self.drive.send_goal_async(message, goal_uuid=UUID(uuid=list(uid.bytes)))

        record, future = start_goal(self.run, "/navigate_to_pose", arm_and_send)
        handle = self.result(future, timeout=8)
        uid = bytes(handle.goal_id.uuid).hex()
        update_goal(record, "ACCEPTED" if handle.accepted else "REJECTED")
        if not handle.accepted:
            return False, "rejected"
        result = handle.get_result_async()
        began=monotonic()
        deadline, next_sample = began+55, 0.0
        reason, safety_key, plan_version = None, None, None
        incompatible_revision = None
        while not result.done() and monotonic()<deadline:
            self.executor.spin_once(timeout_sec=.04)
            if result.done():
                break
            now = monotonic()
            if now<next_sample:
                continue
            next_sample = now+.08
            pose = self.pose()
            active = self.plan_frame
            if pose is None or not active or active[0]<=observed_at_arm:
                if now-began>8:
                    reason="executed_path_missing"
                    break
                continue
            revision, version, points, _ = active
            if not points or dist(points[-1],goal.xy())>.25:
                self.permit(uid,False,plan_version)
                if incompatible_revision!=revision:
                    incompatible_revision=revision
                    self.log("foreign_plan_ignored",uuid=uid,revision=revision,
                             endpoint=points[-1] if points else None,target=asdict(goal))
                if now-began>8:
                    reason="executed_path_target_mismatch"
                    break
                continue
            if now-self.map_at>2.5:
                reason="live_map_expired"
                break
            remaining_index=min(range(len(points)), key=lambda index:dist(points[index],pose.xy()))
            remaining=points[remaining_index:]
            key=(version,self.map_record["map_id"],remaining_index)
            if safety_key!=key:
                valid=swept([pose.xy(), *remaining], self.live_grid, self.cost)
                safety_key=key
            if not valid:
                self.log("executed_path_invalid", uuid=uid, map=self.map_record, version=version, pose=asdict(pose))
                reason="swept_path_invalidated_by_live_map"
                break
            if version!=plan_version:
                plan_version=version
                self.log("executed_path", uuid=uid, map=self.map_record, path_version=version, revision=revision,
                         points=points, initial_sweep="known_free")
            # Keep the controller within a known stopping envelope beyond the current pose.
            # This is an extra gate. It neither replaces Nav2 collision monitoring nor applies GT.
            look=(pose.x+.15*cos(pose.yaw),pose.y+.15*sin(pose.yaw))
            corridor=swept([pose.xy(),look],self.live_grid)
            self.permit(uid, corridor, plan_version)
            self.log("execution_sample", uuid=uid, map_sequence=self.grid_sequence, map_id=self.map_record["map_id"],
                     path_version=version, pose=asdict(pose), swept_known_free=valid, stopping_envelope=corridor)
            moved=dist(pose.xy(),current.xy())
            if self.stop_in_transit and moved>.08:
                probe=motion(self.run, {"op":"claim","run_id":self.run.name,"client":"p2-nav-exclusive-probe"})
                if probe.get("ok"):
                    raise PlanningError("TELEOP was allowed to claim during the Nav2 Action")
                self.log("teleop_rejected_while_nav_active", uuid=uid, decision=probe)
                self.log("request_r3_in_transit", uuid=uid, pose=asdict(pose), movement_m=moved)
                return False, "r3_in_transit"
            if (may_replan and not self.did_replan and moved>.07 and self.map_record["map_id"]!=seen_map["map_id"]
                    and (self.map_record["known"]!=seen_map["known"] or self.map_record["free"]!=seen_map["free"])):
                self.log("replan_trigger", uuid=uid, reason="new_slam_information_during_motion",
                         previous=seen_map, current=self.map_record, moving_pose=asdict(pose), moved_m=moved,
                         prior_path_version=version)
                self.did_replan=True
                reason="new_slam_information_during_motion"
                break
        self.permit(uid, False, plan_version)
        if not result.done():
            reason = reason or "navigation_timeout"
            cancel = self.result(handle.cancel_goal_async(), timeout=5)
            canceled_ids=[bytes(x.goal_id.uuid).hex() for x in cancel.goals_canceling]
            self.log("nav_cancel", uuid=uid, reason=reason, return_code=cancel.return_code, ids=canceled_ids)
            if cancel.return_code!=0 or uid not in canceled_ids:
                raise PlanningError("ACTIVE Navigation cancellation was not acknowledged")
        terminal = self.result(result, timeout=9).status
        update_goal(record,"FINISHED")
        self.log("nav_terminal", uuid=uid, status=terminal, reason=reason, map=self.map_record,
                 target=asdict(goal), pose=asdict(self.pose()) if self.pose() else None)
        if reason and terminal!=GoalStatus.STATUS_CANCELED:
            raise PlanningError("dynamically canceled action did not report CANCELED")
        return terminal==GoalStatus.STATUS_SUCCEEDED, reason

    def go(self, goal, preview, name, allow_map_replan):
        ok, reason = self.execute_leg(goal, preview, name, allow_map_replan)
        if reason in {"new_slam_information_during_motion","swept_path_invalidated_by_live_map"}:
            self.await_rest()
            self.snapshot("after-active-cancel")
            plan=self.approved_path(self.pose(),goal)
            self.log("replanned", reason=reason, map=self.map_record, points=plan, target=asdict(goal))
            return self.execute_leg(goal, plan, name+"-replan", False)
        return ok, reason


def main():
    with DynamicExplorer() as nav:
        nav.await_rest()
        nav.snapshot("initial")
        home=nav.pose()
        initial=dict(nav.map_record)
        nav.log("exploration_start", home=asdict(home), map=initial)
        sent, visited = [], []
        for step in range(5):
            nav.snapshot(f"candidates-{step}")
            source=nav.pose()
            choices=[]
            rejected=[]
            options=goals(nav.live_grid,nav.cost,source.xy(),sent,limit=24,survey_from=source.xy())
            for candidate in options:
                original=Pose(candidate.x,candidate.y,candidate.yaw)
                span=dist(source.xy(),original.xy())
                for setback in (0,.075,.15,.225):
                    if span-setback < .30:
                        break
                    fraction=setback/span
                    target=Pose(original.x+(source.x-original.x)*fraction,
                                original.y+(source.y-original.y)*fraction,original.yaw)
                    if any(dist(target.xy(), prior)<.48 for prior in sent):
                        continue
                    try:
                        path=nav.approved_path(source,target)
                        nav.approved_path(target,home)
                    except NoPath as error:
                        rejected.append({"frontier":asdict(candidate),"goal":asdict(target),"reason":str(error)})
                        continue
                    choices.append((candidate.gain_cells/(length(path)+.5+2*setback),target,path))
                    break
            nav.log("frontier_candidates", step=step, map=nav.map_record, count=len(options),
                     accepted=[asdict(row[1]) for row in choices], rejected=rejected)
            if not choices:
                break
            _, target, path=max(choices,key=lambda row:row[0])
            sent.append(target.xy())
            try:
                ok, reason=nav.go(target,path,f"frontier-{step}",True)
            except NoPath:
                ok,reason=False,"no_safe_replanned_path"
            if reason=="r3_in_transit":
                return 0
            if ok:
                visited.append(target.xy())
            nav.wait_for_scan_map()
            if len(visited)>=2 and nav.did_replan and nav.map_record["known"]-initial["known"]>=500:
                break
        nav.await_rest()
        nav.snapshot("before-home")
        returned=False
        for attempt in range(1,4):
            try:
                path=nav.approved_path(nav.pose(),home)
                returned,_=nav.go(home,path,f"home-{attempt}",False)
            except NoPath as error:
                nav.log("home_path_rejected",attempt=attempt,reason=str(error),map=nav.map_record)
            if returned:
                break
            if attempt<3:
                nav.await_rest()
                nav.wait_for_scan_map()
                nav.snapshot(f"home-retry-{attempt}")
        nav.await_rest(stable_s=2)
        nav.snapshot("after-home")
        duplicate_count=sum(any(dist(current,previous)<.48 for previous in visited[:i])
                            for i,current in enumerate(visited))
        nav.log("exploration_complete", arrived=visited, repeats=duplicate_count, returned_home=returned,
                map=nav.map_record, home=asdict(home), final=asdict(nav.pose()),
                dynamic_replan_seen=nav.did_replan)
        return 0 if len(visited)>=2 and returned and nav.did_replan else 1


if __name__=="__main__":
    raise SystemExit(main())

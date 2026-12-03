"""Explore a fresh SLAM map with confirmed safe-frontier routes and an R3 lease."""
from dataclasses import asdict
import gzip
import json
from math import atan2, dist, pi
from pathlib import Path
import sys
from time import monotonic

import numpy as np
import rclpy
from action_msgs.msg import GoalStatus
from nav_msgs.msg import OccupancyGrid
from nav2_msgs.action import ComputePathToPose, NavigateToPose
from nav2_msgs.srv import GetCostmap
from rclpy.action import ActionClient
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener
from unique_identifier_msgs.msg import UUID

from runtime12 import runtime10
from frontier import goals
from gateway import motion
from planning import NoPath, PlanningError, Pose, length
from stop_submission import start_goal, update_goal
from viewpoints import Grid, Snapshot
from w266_map_contract import MapInfo, compute_map_id


def yaw(q):
    return atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2))


class Explorer(Snapshot):
    def __enter__(self):
        self.run = Path(sys.argv[1]).resolve()
        self.context = rclpy.Context()
        rclpy.init(context=self.context)
        self.node = rclpy.create_node("w211_frontier", context=self.context)
        self.executor = SingleThreadedExecutor(context=self.context)
        self.executor.add_node(self.node)
        self.grid = None
        self.grid_sequence = 0
        self.node.create_subscription(OccupancyGrid, "/map", self.receive,
                                      QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.client = ActionClient(self.node, ComputePathToPose, "/compute_path_to_pose")
        self.drive = ActionClient(self.node, NavigateToPose, "/navigate_to_pose")
        self.cost_client = self.node.create_client(GetCostmap, "/global_costmap/get_costmap")
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self.node, spin_thread=False)
        try:
            for endpoint in (self.client, self.drive):
                if not endpoint.wait_for_server(timeout_sec=10):
                    raise PlanningError("Online Nav2 endpoint unavailable")
            if not self.cost_client.wait_for_service(timeout_sec=5):
                raise PlanningError("Online costmap unavailable")
            until = monotonic() + 12
            while monotonic() < until:
                self.executor.spin_once(timeout_sec=.15)
                if self.grid is not None and self.pose() is not None:
                    break
            else:
                raise PlanningError("SLAM map and transform unavailable")
            return self
        except Exception:
            self.__exit__(None, None, None)
            raise

    def receive(self, grid):
        self.grid = grid
        self.grid_sequence += 1

    def wait_for_scan_map(self):
        # The installed mapper publishes at 5 sim seconds. Give it a fresh
        # publication before measuring gain or choosing the next frontier.
        sequence, deadline = self.grid_sequence, monotonic() + 11
        while self.grid_sequence <= sequence and monotonic() < deadline:
            self.executor.spin_once(timeout_sec=.18)
        stamp=self.grid.header.stamp if self.grid is not None else None
        self.log("map_publication_wait",initial_sequence=sequence,final_sequence=self.grid_sequence,
                 map_stamp_sim_s=stamp.sec+stamp.nanosec/1e9 if stamp else None)

    def pose(self):
        try:
            tf = self.tf.lookup_transform("map", "base_footprint", Time()).transform
        except TransformException:
            return None
        return Pose(tf.translation.x, tf.translation.y, yaw(tf.rotation))

    def snapshot(self, label):
        for _ in range(8):
            self.executor.spin_once(timeout_sec=.05)
        self.refresh()
        grid = self.grid
        publishers = [p.node_name for p in self.node.get_publishers_info_by_topic("/map")]
        if grid.header.frame_id != "map" or publishers != ["slam_toolbox"]:
            raise PlanningError(f"Expected a single SLAM Toolbox map, received {publishers}")
        m = grid.info
        pos = m.origin.position
        self.info = MapInfo(m.width, m.height, m.resolution, pos.x, pos.y, yaw(m.origin.orientation))
        self.version = compute_map_id(self.info, grid.data)
        self.static = Grid(self.info, np.asarray(grid.data).reshape(m.height, m.width), lambda v: v != 0)
        grid_data = self.document()
        with gzip.open(self.run / f"map-{label}.json.gz", "wt", encoding="utf-8") as file:
            json.dump(grid_data, file)
        stamp=grid.header.stamp
        return {"map_id": self.version, "known": int(np.count_nonzero(self.static.data >= 0)),
                "free": int(np.count_nonzero(self.static.data == 0)), "unknown": int(np.count_nonzero(self.static.data < 0)),
                "resolution": m.resolution,"map_sequence":self.grid_sequence,
                "map_stamp_sim_s":stamp.sec+stamp.nanosec/1e9}

    def log(self, event, **data):
        with (self.run / "exploration-events.jsonl").open("a", encoding="utf-8") as stream:
            stream.write(json.dumps({"event": event, "monotonic": monotonic(), **data}) + "\n")

    def await_rest(self, stable_s=0):
        deadline = monotonic() + 17
        since = None
        while monotonic() < deadline:
            state = motion(self.run, {"op": "state", "run_id": self.run.name})
            if state.get("ready") and state.get("restful") and not state.get("owner"):
                since = monotonic() if since is None else since
                if monotonic() - since >= stable_s:
                    return
            else:
                since = None
            self.executor.spin_once(timeout_sec=.14)
        raise PlanningError("R3 did not establish a stationary admission window")

    def navigate(self, goal):
        self.await_rest()
        message = NavigateToPose.Goal(pose=self.stamped(goal))

        def arm_and_send(uid):
            decision = motion(self.run, {"op": "nav_arm", "run_id": self.run.name, "action": "/navigate_to_pose",
                                         "uuid": uid.hex})
            if not decision.get("ok"):
                raise PlanningError(f"R3 rejected exploration lease: {decision}")
            return self.drive.send_goal_async(message, goal_uuid=UUID(uuid=list(uid.bytes)))

        record, future = start_goal(self.run, "/navigate_to_pose", arm_and_send)
        handle = self.result(future, timeout=8)
        update_goal(record, "ACCEPTED" if handle.accepted else "REJECTED")
        if not handle.accepted:
            raise PlanningError("Nav2 rejected the frontier goal")
        result = handle.get_result_async()
        deadline = monotonic() + 70
        trajectory = []
        last = 0.0
        while not result.done() and monotonic() < deadline:
            self.executor.spin_once(timeout_sec=.10)
            if monotonic() - last >= .22:
                pose = self.pose()
                if pose is not None:
                    trajectory.append([monotonic(), *pose.xy(), pose.yaw])
                last = monotonic()
        if not result.done():
            cancellation = self.result(handle.cancel_goal_async(), timeout=5)
            self.log("navigation_timeout", goal=asdict(goal), cancel_return_code=cancellation.return_code)
        status = self.result(result, timeout=8).status
        update_goal(record, "FINISHED")
        endpoint = self.pose()
        self.log("navigation", uuid=bytes(handle.goal_id.uuid).hex(), goal=asdict(goal), status=status,
                 arrival=asdict(endpoint) if endpoint else None, trajectory=trajectory)
        return status == GoalStatus.STATUS_SUCCEEDED


def main():
    with Explorer() as nav:
        home = nav.pose()
        prior = []
        arrivals = 0
        survey_from = home.xy()
        previous_version = None
        initial_known = None
        termination = "step_budget"
        for step in range(4):
            facts = nav.snapshot(f"before-{step}")
            if initial_known is None:
                initial_known = facts["known"]
            if arrivals >= 2 and facts["known"] - initial_known >= 1000:
                nav.log("exploration_budget_met", arrivals=arrivals, known_delta=facts["known"] - initial_known)
                termination = "known_area_budget"
                break
            source = nav.pose()
            options = []
            rejected = []
            estimates = {}
            if previous_version and facts["map_id"] != previous_version:
                survey_from = source.xy()
            previous_version = facts["map_id"]
            for row in goals(nav.static, nav.cost, source.xy(), prior, limit=10, survey_from=survey_from):
                goal = Pose(row.x, row.y, row.yaw)
                try:
                    path = nav.leg(source, goal)
                    nav.leg(goal, home)
                except NoPath:
                    rejected.append(asdict(row))
                    continue
                score = row.gain_cells * nav.info.resolution ** 2 / (length(path) + .5)
                estimates[goal.xy()] = {"gain_cells":row.gain_cells,"frontier_cells":row.frontier_cells}
                options.append((score, goal, path))
            nav.log("frontier_candidates", map=facts, paths=[{"gain_per_m": score, "goal": asdict(pose), "path": path}
                                                             | estimates[pose.xy()] for score, pose, path in options],
                    rejected=rejected)
            if not options:
                termination = "no_admissible_frontier"
                break
            _, goal, _ = max(options, key=lambda r: (dist(r[1].xy(), survey_from) >= .55, r[0]))
            prior.append(goal.xy())
            success = nav.navigate(goal)
            if not success:
                # Retry once after refreshing the actual pose and both grids.
                nav.wait_for_scan_map()
                nav.snapshot(f"retry-{step}")
                current = nav.pose()
                if current and not nav.check(goal):
                    try:
                        nav.leg(current, goal)
                        nav.leg(goal, home)
                    except NoPath:
                        pass
                    else:
                        success = nav.navigate(goal)
            if success:
                arrivals += 1
            nav.wait_for_scan_map()
        end = nav.snapshot("after")
        nav.log("exploration_termination", reason=termination, arrivals=arrivals, map_before_home=end)
        returned = False
        for attempt in range(1, 4):
            current = nav.pose()
            heading_error = abs((current.yaw - home.yaw + pi) % (2 * pi) - pi)
            if attempt == 1 and dist(current.xy(), home.xy()) < .08 and heading_error < .07:
                returned = True
                break
            if nav.check(home):
                raise PlanningError("HOME is no longer clear in the SLAM map")
            try:
                path = nav.leg(current, home)
            except NoPath:
                nav.log("home_path_unavailable", attempt=attempt)
            else:
                nav.log("home_path", points=path, length_m=length(path), attempt=attempt)
                returned = nav.navigate(home)
                if returned:
                    break
            nav.wait_for_scan_map()
            nav.snapshot(f"home-retry-{attempt}")
        nav.await_rest(stable_s=3)
        nav.wait_for_scan_map()
        end = nav.snapshot("after-home")
        nav.log("exploration_complete", frontier_arrivals=arrivals, home_return=returned, map=end)
    return 0 if arrivals and returned else 1


if __name__ == "__main__":
    raise SystemExit(main())

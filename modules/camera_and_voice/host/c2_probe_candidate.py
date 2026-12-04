"""W2.67-15/C2 preflight with W2.67-21 costmap diagnostics."""
import json
import os
from pathlib import Path
import sys
from time import monotonic, sleep

import rclpy
from action_msgs.msg import GoalStatusArray
from geometry_msgs.msg import Twist
from lifecycle_msgs.srv import GetState
from nav_msgs.msg import OccupancyGrid
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_srvs.srv import Trigger

from costmap_diagnostics import probe_unfreeze

HERE = Path(__file__).resolve().parent
ARTIFACTS = HERE.parents[1]
sys.path.insert(0, str(ARTIFACTS / "simulation_standby"))
sys.path.insert(0, str(ARTIFACTS / "map_and_control_ui/src"))

from common import atomic_json, motion_state, read_json  # noqa: E402
from w266_map_contract import MapInfo, compute_map_id  # noqa: E402

LIFECYCLE = ["amcl", "map_server", "planner_server", "controller_server", "bt_navigator",
             "behavior_server", "velocity_smoother", "collision_monitor", "waypoint_follower",
             "smoother_server"]
ACTIVE_STATES = {1, 2, 3}  # GoalStatus: ACCEPTED / EXECUTING / CANCELING


def spin_until(node, future, timeout):
    until = monotonic() + timeout
    while not future.done() and monotonic() < until:
        rclpy.spin_once(node, timeout_sec=0.05)
    return future if future.done() else None


def main(run_dir):
    run = Path(run_dir).resolve()
    checks = {}

    def check(name, ok, detail):
        checks[name] = {"ok": bool(ok), "detail": detail}

    rclpy.init()
    node = Node("c2_preflight", parameter_overrides=[Parameter("use_sim_time", Parameter.Type.BOOL, True)])
    try:
        state = read_json(run / "state.json")
        map_json = read_json(run / "map.json")

        # Lifecycle nodes.
        lifecycle = {}
        for name in LIFECYCLE:
            label = None
            for attempt in range(2):
                client = node.create_client(GetState, f"/{name}/get_state")
                try:
                    if client.wait_for_service(timeout_sec=8):
                        future = client.call_async(GetState.Request())
                        done = spin_until(node, future, 12)
                        if done is not None:
                            label = done.result().current_state.label
                except Exception as error:  # noqa: BLE001 - receipt records the failure
                    label = f"error:{type(error).__name__}"
                node.destroy_client(client)
                if label is not None:
                    break
            lifecycle[name] = label
        check("lifecycle_all_active", all(v == "active" for v in lifecycle.values()), lifecycle)

        # Map identity and content.
        holder = {}
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                         reliability=ReliabilityPolicy.RELIABLE)
        map_sub = node.create_subscription(OccupancyGrid, "/map", lambda m: holder.setdefault("map", m), qos)
        until = monotonic() + 12
        while "map" not in holder and monotonic() < until:
            rclpy.spin_once(node, timeout_sec=0.1)
        map_info = {}
        map_ok = False
        if "map" in holder:
            msg = holder["map"]
            info = msg.info
            origin = info.origin
            q = origin.orientation
            import math
            yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2))
            contract = MapInfo(info.width, info.height, info.resolution, origin.position.x,
                               origin.position.y, yaw, msg.header.frame_id)
            digest = compute_map_id(contract, list(msg.data))
            map_info = {"frame": msg.header.frame_id, "width": info.width, "height": info.height,
                        "resolution": info.resolution,
                        "origin": [origin.position.x, origin.position.y, yaw],
                        "map_id": digest, "declared": (map_json or {}).get("version"),
                        "declared_size": [(map_json or {}).get("width"), (map_json or {}).get("height")]}
            map_ok = (msg.header.frame_id == "map"
                      and digest == (map_json or {}).get("version")
                      and [info.width, info.height] == [(map_json or {}).get("width"),
                                                        (map_json or {}).get("height")])
        node.destroy_subscription(map_sub)
        check("map_current", map_ok, map_info)

        # Dynamic costmap updates must be enabled (R2 overlay freeze service).
        service = "/planner_server/costmap_unfreeze"
        unfreeze = node.create_client(Trigger, service)

        def request_unfreeze(timeout_s):
            future = unfreeze.call_async(Trigger.Request())
            done = spin_until(node, future, timeout_s)
            if done is None:
                return None
            response = done.result()
            if response is None:
                raise ValueError("completed unfreeze request has no result")
            return response

        try:
            result = probe_unfreeze(service,
                                    lambda timeout: unfreeze.wait_for_service(timeout_sec=timeout),
                                    request_unfreeze)
        finally:
            node.destroy_client(unfreeze)
        checks["costmap_unfrozen"] = result

        # Nav2 action servers needed by preview and execution.
        servers = {}
        for topic, kind in (("/compute_path_to_pose", "nav2_msgs.action.ComputePathToPose"),
                            ("/navigate_to_pose", "nav2_msgs.action.NavigateToPose")):
            from importlib import import_module
            module, cls = kind.rsplit(".", 1)
            action_type = getattr(import_module(module), cls)
            client = ActionClient(node, action_type, topic)
            servers[topic] = client.wait_for_server(timeout_sec=5)
            client.destroy()
        check("nav2_action_servers", all(servers.values()), servers)

        # No leftover navigation goal.
        statuses = []
        sub = node.create_subscription(GoalStatusArray, "/navigate_to_pose/_action/status",
                                       lambda m: statuses.append(m), 10)
        until = monotonic() + 2.5
        while monotonic() < until:
            rclpy.spin_once(node, timeout_sec=0.05)
        node.destroy_subscription(sub)
        active_goals = []
        if statuses:
            active_goals = [row.goal_info.goal_id.uuid.hex() for row in statuses[-1].status_list
                            if row.status in ACTIVE_STATES]
        status_publishers = [[e.node_name, e.node_namespace] for e in
                             node.get_publishers_info_by_topic("/navigate_to_pose/_action/status")]
        check("no_active_nav_goal", not active_goals,
              {"frames": len(statuses), "active": active_goals, "publishers": status_publishers})

        # Last /cmd_vel command observed before motion.
        twists = []
        sub = node.create_subscription(Twist, "/cmd_vel", lambda m: twists.append(m), 10)
        until = monotonic() + 1.5
        while monotonic() < until:
            rclpy.spin_once(node, timeout_sec=0.05)
        node.destroy_subscription(sub)
        last_cmd = None if not twists else {"linear": twists[-1].linear.x, "angular": twists[-1].angular.z}
        cmd_publishers = [[e.node_name, e.node_namespace] for e in
                          node.get_publishers_info_by_topic("/cmd_vel")]

        # Motion arbiter: no lease, restful, ready, zero velocity.
        motion = {}
        try:
            motion = motion_state(f"/tmp/w267-closeout-{run.name}/motion.sock", run.name)
        except (OSError, ValueError) as error:
            motion = {"error": f"{type(error).__name__}: {error}"}
        velocity = motion.get("velocity") or {}
        zero = (abs(velocity.get("linear", 1.0)) <= 1e-9 and abs(velocity.get("angular", 1.0)) <= 1e-9)
        check("arbiter_ready_and_restful", bool(motion.get("ok") and motion.get("ready")
                                                and motion.get("restful")), motion)
        check("no_motion_lease", motion.get("owner") is None
              and motion.get("armed_action") is False
              and motion.get("lease_handle_present") is False,
              {"owner": motion.get("owner"), "armed_action": motion.get("armed_action"),
               "lease_handle_present": motion.get("lease_handle_present")})
        check("velocity_zero", zero and (last_cmd is None or
              (abs(last_cmd["linear"]) <= 1e-6 and abs(last_cmd["angular"]) <= 1e-6)),
              {"arbiter": velocity, "last_cmd_vel": last_cmd})
        check("topology_verified", motion.get("topology_verified") is True,
              {"topology_verified": motion.get("topology_verified")})

        # STOP chain ready: worker saw all three motion action servers.
        ready = read_json(run / "control/stop_worker_ready.json") if (run / "control/stop_worker_ready.json").is_file() else {}
        check("stop_chain_ready", ready.get("run_id") == run.name
              and set(ready.get("actions", [])) == {"/navigate_to_pose", "/navigate_through_poses",
                                                   "/follow_waypoints"}, ready)

        observer_pid = None
        try:
            import importlib
            run_meta = read_json(run / "run_meta.json")
            observer_pid = run_meta.get("observer_pid")
        except (OSError, ValueError):
            run_meta = {}
        observer_alive = bool(observer_pid and Path(f"/proc/{observer_pid}").exists())
        check("observer_alive", observer_alive, {"pid": observer_pid})

        failed = [name for name, item in checks.items() if not item["ok"]]
        record = {"schema": "w26715.s2.c2.preflight.1", "run_id": run.name,
                  "monotonic": monotonic(), "utc": __import__("datetime").datetime.now(
                      __import__("datetime").timezone.utc).isoformat(timespec="seconds"),
                  "ok": not failed, "failed": failed, "checks": checks,
                  "lifecycle": lifecycle, "map": map_info, "motion": motion,
                  "stop_chain": ready, "action_status": {"frames": len(statuses),
                                                         "active": active_goals,
                                                         "publishers": status_publishers},
                  "cmd_vel": {"last": last_cmd, "publishers": cmd_publishers},
                  "state_phase": (state or {}).get("phase"),
                  "map_version": (state or {}).get("map_version")}
        atomic_json(run / "c2-preflight.json", record)
        print(json.dumps({"ok": record["ok"], "failed": failed,
                          "costmap_unfrozen": checks["costmap_unfrozen"]["diagnostic"]},
                         ensure_ascii=False), flush=True)
        return 0 if record["ok"] else 1
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    raise SystemExit(main(sys.argv[1]))

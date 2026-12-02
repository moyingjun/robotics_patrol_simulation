"""Reproducible, offline regression for the new guards and 07 compatibility."""

from concurrent.futures import ThreadPoolExecutor
from dataclasses import replace
from importlib import import_module
from pathlib import Path
import sys
from threading import Barrier
import unittest

from launch_overlay import derive
from motion import Denied, Live, MotionArbiter, Owner, Rest, Run, Topology
from operator_bridge import OperatorBridge
from route_gate import RouteGate
from task_handoff import normalize_instruction, patrol_route, resolve_live_task
from teleop import TeleopGateway


class Clock:
    now = 1.0

    def __call__(self):
        return self.now


ONLINE = Run(8848, "w266o_test")
PATROL = Run(8808, "w260_test")
MAP = "sha256:1111111111111111"
GRAPH = Topology(frozenset({"w266_motion_arbiter"}), frozenset({"/cmd_vel_arbitrated"}),
                 frozenset({"velocity_smoother"}), frozenset({"/cmd_vel_smoothed"}),
                 frozenset({"collision_monitor"}))


class Guards(unittest.TestCase):
    def setUp(self):
        self.clock = Clock()
        self.motion = MotionArbiter(self.clock)
        self.gateway = TeleopGateway(self.motion)
        self.route = RouteGate(self.motion, self.clock)
        self.frame = Live(ONLINE, MAP, self.clock(), True, True, False, GRAPH, frozenset(), True)
        self.motion.observe(self.frame)

    def see(self, elapsed=0.01, **fields):
        self.clock.now += elapsed
        self.frame = replace(self.frame, at=self.clock(), **fields)
        self.motion.observe(self.frame)

    def proof(self, brake, results=(), **changes):
        rest = Rest(brake.run, brake.ticket, self.clock(), results, True, True, True, True)
        return replace(rest, **changes)

    def preview(self, multi=False):
        goals = [{"x": 1.0, "y": 0.0, "yaw": 0.0}]
        if multi:
            goals.append({"x": 2.0, "y": 0.0, "yaw": 0.0})
        return self.route.remember_nav2_preview(ONLINE, "tab", (0, 0), {
            "source": "NAV2", "run_id": ONLINE.run_id, "map_id": MAP,
            "waypoints": goals, "path": [[0, 0], [goals[-1]["x"], 0]],
        })

    def authorize(self, route, **kwargs):
        payload = {"run": ONLINE, "map_id": MAP, "client": "tab", "current_xy": (0, 0), "confirmed": True}
        return self.route.authorize(route.plan_id, **{**payload, **kwargs})

    def test_dual_source_claim_is_atomic(self):
        barrier = Barrier(2)
        def compete(source):
            barrier.wait()
            try:
                return self.gateway.claim(ONLINE, source, "test")
            except Denied:
                return None
        with ThreadPoolExecutor(max_workers=2) as executor:
            winners = list(executor.map(compete, ["keyboard", "ros_joy"]))
        self.assertEqual(sum(value is not None for value in winners), 1)

    def test_baseline_docking_publisher_and_peer_motion_block_claim(self):
        self.see(topology=replace(GRAPH, cmd_publishers=frozenset({"collision_monitor", "docking_server"})))
        with self.assertRaises(Denied):
            self.gateway.claim(ONLINE, "keyboard", "tab")
        self.see(topology=GRAPH, peer_has_motion=True)
        with self.assertRaises(Denied):
            self.gateway.claim(ONLINE, "keyboard", "tab")

    def test_keyboard_blur_requires_stop_proof_before_next_source(self):
        lease = self.gateway.claim(ONLINE, "keyboard", "tab")
        self.assertEqual(self.gateway.keyboard(lease, 1, {"KeyW", "Shift"}, focused=True, armed=True), (0.3, 0))
        self.assertEqual(self.motion.output(), (0.3, 0))
        brake = self.gateway.keyboard(lease, 2, set(), focused=False, armed=True)
        self.assertEqual(self.motion.output(), (0, 0))
        with self.assertRaises(Denied):
            self.gateway.claim(ONLINE, "ros_joy", "stick")
        with self.assertRaises(Denied):
            self.motion.settle(self.proof(brake, odom_zero=False))
        self.motion.settle(self.proof(brake))
        self.gateway.claim(ONLINE, "ros_joy", "stick")

    def test_deadman_sequence_and_input_loss(self):
        lease = self.gateway.claim(ONLINE, "browser_gamepad", "tab")
        send = lambda seq, buttons: self.gateway.gamepad(
            lease, seq, 1, 0.1, buttons, low=True, connected=True, focused=True)
        self.assertEqual(send(1, {"LB", "RB"}), (0.10, 0))
        self.assertEqual(send(2, set()), (0, 0))
        with self.assertRaises(Denied):
            send(1, {"LB"})
        self.assertEqual(self.motion.output(), (0, 0))
        send(3, {"LB"})
        self.see(elapsed=0.26)
        self.assertEqual(self.motion.output(), (0, 0))
        self.assertEqual(self.motion.state()["state"], "STOPPING")

    def test_teleop_is_exclusive_with_navigation(self):
        route = self.preview()
        self.gateway.claim(ONLINE, "keyboard", "tab")
        with self.assertRaises(Denied):
            self.authorize(route)
        self.assertEqual(self.motion.output((0.1, 0.1)), (0, 0))

    def test_navigation_has_same_run_action_identity_and_single_use(self):
        route = self.preview()
        for replacement in ({"run": PATROL}, {"client": "another"},
                            {"confirmed": False}, {"current_xy": (0.21, 0)}):
            with self.assertRaises(Denied):
                self.authorize(route, **replacement)
        dispatch = self.authorize(route)
        self.assertEqual(dispatch.action, "/navigate_to_pose")
        self.assertEqual(self.motion.output((0.1, 0.1)), (0, 0))
        self.see(active_goals=frozenset({dispatch.goal_uuid}))
        self.assertEqual(self.motion.output((0.1, 0.1)), (0.1, 0.1))
        with self.assertRaises(Denied):
            self.authorize(route)

    def test_through_poses_stop_requires_matching_canceled_and_gazebo(self):
        dispatch = self.authorize(self.preview(multi=True))
        self.assertEqual(dispatch.action, "/navigate_through_poses")
        self.see(active_goals=frozenset({dispatch.goal_uuid}))
        brake = self.motion.stop(ONLINE)
        self.assertEqual(self.motion.output((0.2, 0.2)), (0, 0))
        for args in [(), (("another", 5),), ((dispatch.goal_uuid, 4),)]:
            with self.assertRaises(Denied):
                self.motion.settle(self.proof(brake, args))
        result = ((dispatch.goal_uuid, 5),)
        with self.assertRaises(Denied):
            self.motion.settle(self.proof(brake, result, gazebo_static=False))
        self.motion.settle(self.proof(brake, result))
        self.assertEqual(self.motion.state()["state"], "STOPPED")
        self.see(active_goals=frozenset())
        self.motion.reset(ONLINE)

    def test_map_change_revokes_navigation_and_prior_preview(self):
        route = self.preview()
        dispatch = self.authorize(self.preview())
        self.see(map_id="sha256:2222222222222222", active_goals=frozenset({dispatch.goal_uuid}))
        self.assertEqual(self.motion.output((0.2, 0.2)), (0, 0))
        self.assertEqual(self.motion.state()["brake"].goals, {dispatch.goal_uuid})
        with self.assertRaises(Denied):
            self.authorize(route)

    def test_preview_cannot_replay_across_stop_and_reset(self):
        route = self.preview()
        brake = self.motion.stop(ONLINE)
        self.motion.settle(self.proof(brake))
        self.see()
        self.motion.reset(ONLINE)
        with self.assertRaises(Denied):
            self.authorize(route)

    def test_patrol_request_never_claims_online_owner(self):
        with self.assertRaises(Denied):
            self.motion.claim(ONLINE, Owner.AUTO_PATROL, "tab")
        self.see(run=PATROL)
        self.assertEqual(self.motion.claim(PATROL, Owner.AUTO_PATROL, "tab").owner, Owner.AUTO_PATROL)

    def test_existing_console_bridge_preserves_scope_and_stop_order(self):
        motion = self.motion
        class ExistingConsole:
            def online_state(self):
                return {"run_id": ONLINE.run_id, "map_id": MAP}

            def navigation_state(self, state, run_id, map_id):
                if (run_id, map_id) != (state["run_id"], state["map_id"]):
                    raise Denied("bad scope")
                return type("Pose", (), {"xy": lambda self: (0, 0)})()

            def preview(self, _body):
                return {"source": "NAV2", "run_id": ONLINE.run_id, "map_id": MAP,
                        "waypoints": [{"x": 1, "y": 0, "yaw": 0}], "path": [[0, 0], [1, 0]]}

            def online_stop(self, payload):
                assert motion.output((1, 1)) == (0, 0)
                assert motion.state()["state"] == "STOPPING"
                return 202, {"run_id": payload["run_id"]}

        bridge = OperatorBridge(ExistingConsole(), motion, self.clock)
        body = {"run_id": ONLINE.run_id, "map_id": MAP}
        result = bridge.preview_map("tab", body)
        dispatch = bridge.reserve_map_action("tab", {**body, "plan_id": result["plan_id"], "confirmed": True})
        self.see(active_goals=frozenset({dispatch.goal_uuid}))
        brake, upstream = bridge.stop(ONLINE)
        self.assertEqual(brake.goals, {dispatch.goal_uuid})
        self.assertEqual(upstream, (202, {"run_id": ONLINE.run_id}))
        self.assertEqual(motion.state()["state"], "STOPPING")

    def test_launch_only_changes_velocity_smoother(self):
        source = (
            "# Jazzy sample\r\n"
            "Node(package='nav2_controller', remappings=[('cmd_vel', 'cmd_vel_nav')])\r\n"
            "Node(package='nav2_velocity_smoother', remappings=[('cmd_vel', 'cmd_vel_nav')])\r\n"
            "ComposableNode(package='nav2_velocity_smoother', remappings=[('cmd_vel', 'cmd_vel_nav')])\r\n"
        )
        expected = source.splitlines(keepends=True)
        expected[2:] = [line.replace("cmd_vel_nav", "cmd_vel_arbitrated") for line in expected[2:]]
        self.assertEqual(derive(source), "".join(expected))
        with self.assertRaises(ValueError):
            derive(expected[2])


class Inventory(unittest.TestCase):
    def test_candidate_parser_and_same_run_inventory_and_route(self):
        planning = import_module("planning")
        warehouse = planning.Warehouse(PROJECT)
        text = "去 A 区检查第二层所有货位，优先检查距离当前位置最近的目标，完成后回到 HOME。"
        task = warehouse.interpret(normalize_instruction(text))
        self.assertEqual(task["order"], "nearest")
        self.assertTrue(task["return_home"])
        sku_id = next(iter(warehouse.sku_names))
        moved = next(row for row in warehouse.slots if row["sku"] != sku_id)
        rows = [{"slot_id": row["slot_id"], "state": "occupied" if row == moved else "unknown",
                 "sku_id": sku_id if row == moved else None} for row in warehouse.slots]
        state = {"source": "LIVE", "run": {"id": PATROL.run_id, "active": True},
                 "inventory": {"run_id": PATROL.run_id, "scenario": "SCN-A", "slots": rows}}
        resolved = resolve_live_task(warehouse, task, state, PATROL)
        self.assertEqual(len(resolved["slots"]), 4)
        sku_task = {**task, "targets": [{"sku": sku_id}]}
        self.assertEqual(resolve_live_task(warehouse, sku_task, state, PATROL)["slots"][0]["slot_id"], moved["slot_id"])
        for stale in ({**state, "source": "ARCHIVE"}, {**state, "inventory": {**state["inventory"], "run_id": "stale"}}):
            with self.assertRaises(Denied):
                resolve_live_task(warehouse, task, stale, PATROL)
        order = [*reversed(resolved["stations"]), "HOME"]
        materialized = patrol_route(warehouse.route, resolved, order, run=PATROL, map_id=MAP,
                                    planner_run=PATROL, planner_map_id=MAP)
        self.assertEqual([s["name"] for s in materialized["stations"]], order[:-1])
        self.assertEqual(materialized["home"], warehouse.route["home"])
        with self.assertRaises(Denied):
            patrol_route(warehouse.route, resolved, order, run=PATROL, map_id=MAP,
                         planner_run=ONLINE, planner_map_id=MAP)


if __name__ == "__main__":
    if len(sys.argv) != 3:
        raise SystemExit("usage: test_integration.py PROJECT_ROOT W2.67-07_RETRY_CANDIDATE.zip")
    PROJECT = Path(sys.argv[1])
    sys.path.insert(1, str(Path(sys.argv[2])) + "/w2_67_07")
    unittest.main(argv=[sys.argv[0]], verbosity=2)

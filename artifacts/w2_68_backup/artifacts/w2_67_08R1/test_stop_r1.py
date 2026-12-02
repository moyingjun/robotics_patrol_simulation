"""Exercise the new STOP wire protocol, dispatch races and telemetry gate."""

from dataclasses import replace
from hashlib import sha256
import json
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace as NS
from unittest.mock import patch
import unittest
import sys

from deploy_overlay import EXPECTED, overlay
from guarded_motion import GuardedMotion
from motion import Denied, Live, Owner, Run, Topology
from route_gate import Dispatch
from stop_all import StopAll

ROOT = Path(__file__).resolve().parent
BASE = ROOT.parent / "w2_67_05"
sys.path.insert(0, str(BASE / "backend" / "src"))
sys.path.insert(0, str(BASE / "backend" / "tools"))
from ros_stop_all import RosStop
from stop_submission import outstanding
from w266_stop_control import QuietWindow


POSE, THROUGH, FOLLOW = "/navigate_to_pose", "/navigate_through_poses", "/follow_waypoints"
P, T, F = "a" * 32, "b" * 32, "c" * 32


class Clock:
    at = 1.0

    def __call__(self):
        return self.at


class Future:
    def __init__(self, clock, at, value):
        self.clock, self.at, self.value = clock, at, value

    def done(self):
        return self.clock() >= self.at

    def result(self):
        return self.value


class Transport:
    actions = (POSE, THROUGH, FOLLOW)

    def __init__(self, clock, active=(), *, hang=None, late=None, quiet=True, submissions=()):
        self.clock, self.seen_active, self.active = clock, set(active), set(active)
        self.terminal_at, self.calls = {}, []
        self.final_status = {}
        self.hang, self.late, self.settled = hang, late, quiet
        self.submissions, self.missing = set(submissions), set()

    def poll(self, deadline):
        self.clock.at = min(deadline, round(self.clock() + .05, 7))
        if self.late and self.clock() >= self.late[0]:
            _, action, uuid = self.late
            self.active.add((action, uuid))
            self.seen_active.add((action, uuid))
            self.late = None
        self.active = {key for key in self.active if self.terminal_at.get(key, 1e10) > self.clock()}

    def ready(self, action):
        return action not in self.missing

    def active_goals(self):
        return self.active

    def pending_submissions(self):
        return self.submissions

    def cancel(self, action, goal):
        self.calls.append(("cancel", action, goal))
        goals = [key for key in self.active if key[0] == action and (goal is None or key[1] == goal)]
        for key in goals:
            self.terminal_at[key] = self.clock() + .13
        delay = 1e10 if self.hang == ("ack", action) else self.clock() + .04
        ids = [NS(goal_id=NS(uuid=list(bytes.fromhex(item)))) for _, item in goals]
        return Future(self.clock, delay, NS(return_code=0, goals_canceling=ids))

    def get_result(self, action, goal):
        self.calls.append(("result", action, goal))
        key = (action, goal)
        delay = 1e10 if self.hang == ("result", action) else self.terminal_at.get(key, self.clock() + .08)
        return Future(self.clock, delay, NS(status=self.final_status.get(key, 5), result=NS(error_code=0)))

    def begin_quiet(self, now):
        self.quiet_start = now

    def quiet_evidence(self, now):
        if self.settled and now - self.quiet_start >= .30:
            return {"quiet": {"window_s": 2.0}, "cmd_samples": 6, "cmd_vel_publishers": ["collision_monitor"]}


class AllActions(unittest.TestCase):
    def run_stop(self, active=(), **options):
        clock = Clock()
        wire = Transport(clock, active, **options)
        trace = []
        return wire, trace, StopAll(wire, lambda event, **info: trace.append((event, info)), clock)

    def test_parallel_cancel_for_parent_and_child_and_through(self):
        wire, trace, stop = self.run_stop(((POSE, P), (THROUGH, T), (FOLLOW, F)))
        result = stop.run(1, 1)
        self.assertTrue(result["ok"], result)
        self.assertEqual(result["phase"], "STOPPED_SETTLED")
        self.assertEqual(result["action_results"], {P: 5, T: 5, F: 5})
        self.assertEqual({action for kind, action, goal in wire.calls if kind == "cancel" and goal is None},
                         {POSE, THROUGH, FOLLOW})
        events = [r["phase"] for e, r in trace if e == "stop_phase"]
        self.assertEqual(events, ["STOP_REQUESTED", "CANCELING", "CANCEL_CONFIRMED", "STOPPING", "STOPPED_SETTLED"])

    def test_ack_timeout_does_not_skip_other_endpoints(self):
        wire, _, stop = self.run_stop(((THROUGH, T), (FOLLOW, F)), hang=("ack", THROUGH))
        result = stop.run(.8, .5)
        self.assertEqual(result["phase"], "STOP_FAILED")
        self.assertTrue(result["unverified_motion_risk"])
        self.assertEqual(result["action_results"][F], 5)
        self.assertIn("cancel_ack_timeout", [x["reason"] for x in result["issues"]])

    def test_successful_ack_and_missing_result_is_failure(self):
        wire, trace, stop = self.run_stop(((THROUGH, T),), hang=("result", THROUGH))
        result = stop.run(.8, .5)
        self.assertTrue(any(x["action"] == THROUGH and T in x["goals_canceling"] for x in result["cancels"]))
        self.assertIn("action_result_timeout", [x["reason"] for x in result["issues"]])
        self.assertNotIn("STOPPED_SETTLED", [r["phase"] for e, r in trace if e == "stop_phase"])

    def test_late_goal_is_canceled_and_stop_violation_is_reported(self):
        wire, _, stop = self.run_stop(((THROUGH, T),), late=(1.45, POSE, P))
        result = stop.run(1, 1)
        self.assertIn(("cancel", POSE, P), wire.calls)
        self.assertIn("goal_became_active_during_STOP", [x["reason"] for x in result["issues"]])
        self.assertFalse(result["ok"])

    def test_succeeded_and_aborted_are_recorded_as_real_terminal_states(self):
        wire, _, stop = self.run_stop(((THROUGH, T), (FOLLOW, F)))
        wire.final_status.update({(THROUGH, T): 4, (FOLLOW, F): 6})
        result = stop.run(1, 1)
        self.assertTrue(result["ok"], result)
        self.assertEqual({item["outcome"] for item in result["action_outcomes"]}, {"SUCCEEDED", "ABORTED"})

    def test_no_quiet_no_stopped_and_missing_provider_blocks(self):
        wire, _, stop = self.run_stop(quiet=False)
        self.assertFalse(stop.run(.8, .7)["ok"])
        wire, _, stop = self.run_stop()
        wire.missing.add(THROUGH)
        result = stop.run(.8, .7)
        self.assertIn("action_endpoint_unavailable", [x["reason"] for x in result["issues"]])

    def test_unresolved_inflight_submission_blocks_settle(self):
        wire, _, stop = self.run_stop(submissions=((THROUGH, T),))
        result = stop.run(.8, 1)
        self.assertFalse(result["ok"])
        self.assertIn("goal_acceptance_unconfirmed", [x["reason"] for x in result["issues"]])

    def test_raw_window_requires_gt_odom_and_fresh_zero_cmd(self):
        io = RosStop.__new__(RosStop)
        io.window, io.cmd_zeros = QuietWindow(), []
        io.emit = lambda *a, **k: None
        io.node = NS(get_publishers_info_by_topic=lambda topic: [NS(node_name="collision_monitor")])
        io.begin_quiet(1.0)
        for index in range(6):
            at = 1 + index / 2
            io.window.on_odom(at, (index, 0), 0.0, 0.0)
            io.window.on_gt(at, {"x": 0.0, "y": 0.0, "yaw_rad": 0.0})
        self.assertIsNone(io.quiet_evidence(3.5))
        io.cmd_zeros.extend((3.0, 3.5))
        self.assertEqual(io.quiet_evidence(3.5)["cmd_samples"], 2)
        with patch("ros_stop_all.monotonic", return_value=3.6):
            io._cmd_vel(NS(linear=NS(x=.01, y=0, z=0), angular=NS(x=0, y=0, z=0)))
        self.assertIsNone(io.quiet_evidence(3.6))


class Boundaries(unittest.TestCase):
    def setUp(self):
        self.clock = Clock()
        self.motion = GuardedMotion(self.clock)
        self.run_id = Run(8848, "test_stop")
        t = Topology(frozenset({"w266_motion_arbiter"}), frozenset({"/cmd_vel_arbitrated"}),
                     frozenset({"velocity_smoother"}), frozenset({"/cmd_vel_smoothed"}),
                     frozenset({"collision_monitor"}))
        self.frame = Live(self.run_id, "map", self.clock(), True, True, False, t, frozenset(), True)
        self.motion.observe(self.frame)

    def test_same_run_gate_drops_queued_next_route_after_stopping(self):
        lease = self.motion.claim(self.run_id, Owner.NAV2, "tab", map_id="map", goals={T})
        command = Dispatch(lease, THROUGH, T, ((0, 0, 0), (1, 1, 0)))
        submitted = []
        self.motion.submit_reserved(command, submitted.append)
        with self.assertRaises(Denied):
            self.motion.submit_reserved(command, submitted.append)
        with self.assertRaises(Denied):
            self.motion.stop(Run(8808, self.run_id.run_id))
        self.motion.stop(self.run_id)
        with self.assertRaises(Denied):
            self.motion.submit_reserved(command, submitted.append)
        with self.assertRaises(Denied):
            self.motion.claim(self.run_id, Owner.TELEOP, "tab")
        self.assertEqual(len(submitted), 1)
        self.assertEqual(self.motion.publish_tick(lambda twist: twist, (.3, .1)), (0, 0))

    def test_deadman_and_network_loss_feed_zero_through_same_arbiter(self):
        lease = self.motion.claim(self.run_id, Owner.TELEOP, "tab")
        self.motion.command(lease, 1, .1, 0., True)
        self.assertEqual(self.motion.publish_tick(lambda x: x), (.1, 0))
        self.motion.command(lease, 2, .1, 0., False)
        self.assertEqual(self.motion.publish_tick(lambda x: x), (0, 0))
        self.motion.command(lease, 3, .1, 0., True)
        self.clock.at += .26
        self.motion.observe(replace(self.frame, at=self.clock()))
        self.assertEqual(self.motion.publish_tick(lambda x: x), (0, 0))
        self.assertIsNone(self.motion.state()["owner"])

    def test_pending_goal_record_stays_visible_and_run_scoped(self):
        with TemporaryDirectory(dir=ROOT) as root:
            run_a, run_b = Path(root) / "run-a", Path(root) / "run-b"
            journal = run_a / "control" / "submissions"
            journal.mkdir(parents=True)
            (journal / f"{T}.json").write_text(json.dumps({"action": THROUGH, "uuid": T, "state": "PENDING"}))
            self.assertEqual(outstanding(run_a, (THROUGH,)), ({(THROUGH, T)}, set()))
            self.assertEqual(outstanding(run_b, (THROUGH,)), (set(), set()))

    def test_overlay_changes_only_three_copies_and_preserves_stop_control(self):
        with TemporaryDirectory(dir=ROOT) as root:
            out = overlay(BASE, Path(root) / "candidate")
            for name, digest in EXPECTED.items():
                self.assertEqual(sha256((BASE / name).read_bytes()).hexdigest(), digest)
                if name.endswith("w266_stop_control.py"):
                    self.assertEqual(sha256((out / name).read_bytes()).hexdigest(), digest)
            self.assertIn("verify_navigation_stop(args.cancel_timeout, emit, run_dir)",
                          (out / "backend/tools/w266_stop_stack.py").read_text())
            self.assertIn("with submission_lock(run_dir)", (out / "backend/src/w266_map_gateway.py").read_text())
            self.assertTrue((out / "W2_67_08R1.diff").is_file())


if __name__ == "__main__":
    sys.argv = [sys.argv[0]]
    unittest.main(verbosity=2)

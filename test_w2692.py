#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""W2.69.2 offline tests — F5.1-C taxonomy, F6.1-E limit, F8 metrics, backend telemetry.

No ROS, no Gazebo, no scene file.  The engine tests drive the official
`patrol_engine.RecoveryPatrolEngine` through the repo's simulated driver
(`modules/mission_manager/tools/sim_driver.py`) with a virtual clock.
"""
import json
import math
import shutil
import tempfile
import types
import unittest
from pathlib import Path

from modules.mission_manager.src import w260_manager as M
from modules.mission_manager.tools.sim_driver import (
    SimControl,
    SimDriver,
    fast_policy,
    small_route,
)
from modules.patrol_integration.integration.host import patrol_engine
from modules.patrol_integration.integration.host import w2692_anchor as anchor
from modules.patrol_integration.integration.host.w2691 import w2691_observation as obs
from modules.reporting.host import w2692_metrics as metrics

REPO = Path(__file__).resolve().parent


class RecoveryDriver(SimDriver):
    """SimDriver + the two recovery hooks the patrol adapter provides."""

    def __init__(self, *args, retreats=None, run=None, stall_stations=None,
                 **kwargs):
        super().__init__(*args, **kwargs)
        self.retreats = list(retreats or [])
        self.retreat_calls = []
        self.goals = []
        self.at_home = False
        self.stall_stations = set(stall_stations or [])
        self.run = run
        self.task_id = "test-task"

    def station_alternates(self, station):
        return [{"name": station["name"] + "_alt", "map": [station["map"][0], station["map"][1]],
                 "yaw": station["yaw"], "alternate": "LEFT"}]

    def _at_station(self, target, tolerance_m=0.12, tolerance_yaw=0.15):
        return False

    def aisle_recovery_goal(self, home, trace=None, **kwargs):
        self.retreat_calls.append({"trace": [list(p) for p in (trace or [])],
                                   "t": self.t})
        for point in self.retreats:
            if [round(point[0], 3), round(point[1], 3)] not in (
                    [round(p[0], 3), round(p[1], 3)] for p in (trace or [])):
                return {"name": "AISLE_RECOVERY", "map": list(point),
                        "yaw": math.atan2(home["map"][1] - point[1],
                                          home["map"][0] - point[0]),
                        "max_plan_length_m": 1.25}
        return None

    def navigate(self, goal, *, watch=None, timeout_s=240.0, via_home=False,
                 obstacle_retry=True):
        self.goals.append({"name": goal.get("name"), "map": goal.get("map"),
                           "via_home": bool(via_home), "t": self.t,
                           "max_plan_length_m": goal.get("max_plan_length_m")})
        out = super().navigate(goal, watch=watch, timeout_s=timeout_s,
                               via_home=via_home)
        if (not out.ok and not out.paused and not out.stopped
                and goal.get("name") in self.stall_stations):
            out.detail["reason"] = "STALLED_STATIONARY"
        return out


def make_engine(name, script=None, retreats=None, policy=None,
                stall_stations=None):
    root = Path(tempfile.mkdtemp(prefix="w2692_" + name + "_"))
    run_dir = root / name
    run_dir.mkdir(parents=True)
    control = SimControl()
    driver = RecoveryDriver(script or {}, control=control, retreats=retreats,
                            run=run_dir, stall_stations=stall_stations)
    pol = policy or fast_policy()
    pol.faults.max_consecutive = 5
    pol.nav.max_attempts = 4
    engine = patrol_engine.RecoveryPatrolEngine(
        small_route(), run_dir, policy=pol, driver=driver,
        home_approach=small_route()["stations"][0])
    engine.watch = control.watch()
    return root, run_dir, control, driver, engine


def events(run_dir):
    rows = []
    path = run_dir / "manager/manager_events.jsonl"
    for line in path.read_text(encoding="utf-8").splitlines():
        try:
            rows.append(json.loads(line))
        except ValueError:
            continue
    return rows


class ActivityTelemetry(unittest.TestCase):
    def test_phase_kwarg_does_not_collide(self):
        source = (REPO / "modules/patrol_integration/integration/host/"
                         "patrol_worker.py").read_text(encoding="utf-8")
        start = source.index("    def set_activity")
        end = source.index("\n    def ", start + 10)
        snippet = "\n".join(line[4:] for line in source[start:end].splitlines())
        namespace = {"monotonic": lambda: 1.0}
        exec(snippet, namespace)  # noqa: S102 - exact source, no user input
        holder = types.SimpleNamespace()
        namespace["set_activity"].__get__(holder, object)(
            "ANCHOR_REDRIVE", station="obs_A2", phase="REACQUIRED")
        self.assertEqual(holder.activity["phase"], "ANCHOR_REDRIVE")
        self.assertEqual(holder.activity["station"], "obs_A2")

    def test_patrol_backend_exposes_activity_and_preserves_admission_hook(self):
        source = (REPO / "modules/patrol_integration/integration/host/"
                         "patrol_backend.py").read_text(encoding="utf-8")
        self.assertIn("def map_navigation_admission(self):", source)
        self.assertIn('"activity": status.get("activity") or {}', source)
        self.assertIn('"nearby_used": status.get("nearby_used") or {}', source)


class AnchorDecision(unittest.TestCase):
    def test_on_anchor(self):
        state = anchor.anchor_decision(anchor=(3.95, -0.6, 1.57),
                                       pose={"x": 3.94, "y": -0.61, "yaw": 1.56},
                                       navigation_idle=True, stopped=False,
                                       paused=False)
        self.assertEqual(state, anchor.ON_ANCHOR)

    def test_backup_viewpoint_requires_redrive(self):
        state = anchor.anchor_decision(anchor=(3.95, -0.6, 1.57),
                                       pose={"x": 2.95, "y": -1.3, "yaw": -1.2},
                                       navigation_idle=True, stopped=False,
                                       paused=False)
        self.assertEqual(state, anchor.REDRIVE)

    def test_yaw_only_mismatch_redrives(self):
        state = anchor.anchor_decision(anchor=(3.95, -0.6, 1.57),
                                       pose={"x": 3.95, "y": -0.6, "yaw": 0.2},
                                       navigation_idle=True, stopped=False,
                                       paused=False)
        self.assertEqual(state, anchor.REDRIVE)

    def test_stop_or_pause_never_drives(self):
        for stopped, paused in ((True, False), (False, True)):
            state = anchor.anchor_decision(anchor=(3.95, -0.6, 1.57),
                                           pose={"x": 2.95, "y": -1.3, "yaw": 0.0},
                                           navigation_idle=True, stopped=stopped,
                                           paused=paused)
            self.assertEqual(state, anchor.DEFER)

    def test_busy_navigator_defers(self):
        state = anchor.anchor_decision(anchor=(3.95, -0.6, 1.57),
                                       pose={"x": 2.95, "y": -1.3, "yaw": 0.0},
                                       navigation_idle=False, stopped=False,
                                       paused=False)
        self.assertEqual(state, anchor.DEFER)

    def test_missing_anchor_or_pose_defers(self):
        self.assertEqual(anchor.anchor_decision(
            anchor=None, pose={"x": 0, "y": 0, "yaw": 0},
            navigation_idle=True, stopped=False, paused=False),
            anchor.NO_ANCHOR)
        self.assertEqual(anchor.anchor_decision(
            anchor=(1, 1, 0), pose=None, navigation_idle=True,
            stopped=False, paused=False), anchor.DEFER)


class WindowTaxonomyW2692(unittest.TestCase):
    def test_sensor_fault_never_admits_backup(self):
        for verdict in (obs.VISION_STALE, obs.INSUFFICIENT_RAW):
            allowed, reason = obs.backup_admission(
                verdict, unresolved_slots=["A1-L1-C1"], candidates_left=3)
            self.assertFalse(allowed, verdict)
            self.assertEqual(reason, obs.TERM_SENSOR_FAULT)

    def test_tf_pose_invalid_never_admits_backup(self):
        allowed, reason = obs.backup_admission(
            obs.TF_POSE_INVALID, unresolved_slots=["A1-L1-C1"], candidates_left=3)
        self.assertFalse(allowed)
        self.assertEqual(reason, obs.TF_POSE_INVALID)

    def test_classify_tf_pose_invalid(self):
        verdict = obs.classify_window(frames=0, raw_saved=4, vision_ok=True,
                                      window_complete=True)
        self.assertEqual(verdict, obs.TF_POSE_INVALID)

    def test_classify_no_raw_before_no_frames(self):
        verdict = obs.classify_window(frames=0, raw_saved=0, vision_ok=True)
        self.assertEqual(verdict, obs.INSUFFICIENT_RAW)

    def test_recoverable_still_admits(self):
        allowed, reason = obs.backup_admission(
            obs.NO_DECIDABLE_FRAMES, unresolved_slots=["A1-L1-C1"],
            candidates_left=2)
        self.assertTrue(allowed)
        self.assertEqual(reason, "RECOVERABLE_FAILURE")

    def test_operator_intent_wins_everything(self):
        for verdict in (obs.STOPPED, obs.PAUSED):
            allowed, reason = obs.backup_admission(
                verdict, unresolved_slots=["A1-L1-C1"], candidates_left=5)
            self.assertFalse(allowed)
            self.assertEqual(reason, verdict)

    def test_failure_classes_cover_all_verdicts(self):
        for verdict in (obs.OK, obs.SHORT_WINDOW, obs.NO_DECIDABLE_FRAMES,
                        obs.INSUFFICIENT_FRAMES, obs.INSUFFICIENT_RAW,
                        obs.VISION_STALE, obs.TF_POSE_INVALID, obs.STOPPED,
                        obs.PAUSED):
            self.assertIn(verdict, obs.FAILURE_CLASS, verdict)


class NearbyRecoveryLimit(unittest.TestCase):
    """F6.1-E: repetition is bounded; the ladder still reaches a terminal."""

    def test_retreat_budget_is_bounded_to_two_per_station(self):
        root, run_dir, control, driver, engine = make_engine(
            "limit", script={"nav": {"obs_A2": ["FAIL", "FAIL", "FAIL", "FAIL"]}},
            retreats=[[2.8, -0.6], [3.0, -0.9]], stall_stations={"obs_A2"})
        try:
            summary = engine.run()
            searches = driver.retreat_calls
            self.assertLessEqual(len(searches), 2, searches)
            rows = events(run_dir)
            skipped = [row for row in rows
                       if row.get("event") == "STATION_SKIPPED"
                       and row.get("station") == "obs_A2"]
            self.assertTrue(skipped, "the exhausted ladder must record a skip")
            self.assertIn(summary["state"], M.TERMINAL)
        finally:
            shutil.rmtree(root, ignore_errors=True)

    def test_second_generation_reads_first_generation_trace(self):
        root, run_dir, control, driver, engine = make_engine(
            "trace", script={"nav": {"obs_A2": ["FAIL", "FAIL", "FAIL", "OK"]}},
            retreats=[[2.8, -0.6], [3.0, -0.9]], stall_stations={"obs_A2"})
        try:
            engine.run()
            first = driver.retreat_calls
            self.assertGreaterEqual(len(first), 1, first)
            self.assertEqual(first[0]["trace"], [])
            engine.close()
            control2 = SimControl()
            driver2 = RecoveryDriver(
                {"nav": {"obs_A2": ["FAIL", "FAIL", "FAIL", "OK"]}},
                control=control2, retreats=[[2.8, -0.6], [3.0, -0.9]],
                run=run_dir, stall_stations={"obs_A2"})
            engine2 = patrol_engine.RecoveryPatrolEngine(
                small_route(), run_dir, policy=fast_policy(), driver=driver2,
                home_approach=small_route()["stations"][0])
            engine2.watch = control2.watch()
            used = engine2._nearby_used("obs_A2")
            self.assertEqual(used, [[2.8, -0.6]], used)
            engine2.run()
            traces = [call["trace"] for call in driver2.retreat_calls]
            self.assertGreaterEqual(len(traces), 1, traces)
            self.assertIn([2.8, -0.6], traces[0])
            engine2.close()
        finally:
            shutil.rmtree(root, ignore_errors=True)

    def test_stall_without_retreat_still_retries_original_goal(self):
        root, run_dir, control, driver, engine = make_engine(
            "noreach", script={"nav": {"obs_A2": ["FAIL", "OK"]}},
            retreats=[], stall_stations={"obs_A2"})
        try:
            summary = engine.run()
            names = [goal["name"] for goal in driver.goals
                     if goal["name"] == "obs_A2"]
            self.assertGreaterEqual(len(names), 2)
            self.assertEqual(summary["state"], "COMPLETED", summary["state"])
        finally:
            shutil.rmtree(root, ignore_errors=True)


class MetricsOutcome(unittest.TestCase):
    def test_completed_with_unknown_slot_is_not_complete(self):
        key, _ = metrics.classify_outcome(
            "COMPLETED", {}, True, {"decided": 11, "target": 12})
        self.assertEqual(key, "EVIDENCE_INCOMPLETE")

    def test_completed_full_coverage_is_complete(self):
        key, _ = metrics.classify_outcome(
            "COMPLETED", {}, True, {"decided": 12, "target": 12})
        self.assertEqual(key, "COMPLETE")

    def test_stopped_beats_everything(self):
        key, _ = metrics.classify_outcome(
            "STOPPED", {}, False, {"decided": 0, "target": 12})
        self.assertEqual(key, "STOPPED")

    def test_home_unreached(self):
        key, _ = metrics.classify_outcome(
            "FAILED", {}, False, None)
        self.assertEqual(key, "HOME_UNREACHED")

    def test_incomplete_is_partial(self):
        key, _ = metrics.classify_outcome(
            "INCOMPLETE", {}, True, {"decided": 3, "target": 12})
        self.assertEqual(key, "PARTIAL")

    def test_missing_data_is_none_not_zero(self):
        nav = metrics.navigation_metrics([], None, None)
        self.assertIsNone(nav["total_nav_goals"])
        self.assertIsNone(nav["progress_stalls"])
        md = metrics.render_markdown({"navigation": nav, "observation": {},
                                      "outcome": {"label": "N/A"}})
        self.assertIn("| 导航目标总数（含 HOME/辅助） | N/A |", md)

    def test_home_result_field_variants(self):
        rows = [{"event": "HOME_RESULT", "result": "HOME_REACHED"},
                {"event": "HOME_RESULT", "result": "HOME_UNREACHED"}]
        nav = metrics.navigation_metrics(rows, None, None)
        self.assertIs(nav["home_reached"], False)
        rows = [{"event": "HOME_RESULT", "ok": True}]
        nav = metrics.navigation_metrics(rows, None, None)
        self.assertIs(nav["home_reached"], True)

    def test_stall_classified_by_kind(self):
        rows = [{"event": "FAULT", "kind": "NAV", "reason": "STALLED_STATIONARY",
                 "station": "obs_A2"}]
        nav = metrics.navigation_metrics(rows, None, None)
        self.assertEqual(nav["progress_stalls"], 1)
        self.assertEqual(nav["stall_reasons"], {"STALLED_STATIONARY": 1})

    def test_pause_ack_is_counted(self):
        rows = [{"event": "PAUSE_ACK", "phase": "PAUSED"},
                {"event": "RESUME_ACK", "phase": "RUNNING"}]
        out = metrics.observation_metrics([], [], rows)
        self.assertEqual(out["pauses"], 1)
        self.assertEqual(out["stop_pause_interruptions"], 1)

    def test_baseline_receipt_is_not_guessed(self):
        obs_metrics = metrics.observation_metrics(
            [], [{"station": "obs_A2", "used": [{"side": "LEFT"}],
                  "unresolved": ["A2-L2-C2"]}], [])
        self.assertIsNone(obs_metrics["newly_confirmed_slots"])
        self.assertEqual(obs_metrics["backup_receipt_format"],
                         "BASELINE_NO_EXPLANATION_FIELDS")

    def test_candidate_receipt_is_explained(self):
        doc = {"station": "obs_A2", "trigger_reason": "UNRESOLVED_SLOTS",
               "termination_reason": "NO_GAIN",
               "used": [{"side": "GAIN_x", "reached": True}],
               "newly_confirmed_slots": [], "unresolved": ["A2-L2-C2"]}
        out = metrics.observation_metrics([], [doc], [])
        self.assertEqual(out["no_gain_backups"], 1)
        self.assertEqual(out["still_unconfirmed_slots"], 1)
        self.assertEqual(out["backup_termination_reasons"], {"NO_GAIN": 1})


if __name__ == "__main__":
    unittest.main(verbosity=2)

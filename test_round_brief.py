"""Offline regression for acceptance classification and Collector fallback."""
import json
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

ART = Path(__file__).resolve().parent / "modules"
sys.path[:0] = [str(ART / "patrol_integration/integration/host"), str(ART / "reporting/host")]
from acceptance_brief import brief
from report_handoff import main
sys.path.insert(0, str(ART / "warehouse_scenarios"))
from round_scene import prepare, preview
sys.path[:0] = [str(ART / "mission_manager/src"), str(ART / "mission_manager/tools")]
from sim_driver import SimDriver, small_route, fast_policy
from w260_manager import MissionEngine


class RoundBriefTest(unittest.TestCase):
    def test_collector_failure_preserves_receipts_and_reports_failure(self):
        with TemporaryDirectory() as folder:
            run = Path(folder) / "test_run"
            task = run / "tasks" / ("a" * 32)
            task.mkdir(parents=True)
            identity = {"run_id": run.name, "task_id": task.name}
            (run / "launcher_result.json").write_text(json.dumps({
                "run_id": run.name, "dest": str(run), "state": "FINISHED"}))
            (task / "engine_summary.json").write_text(json.dumps({
                **identity, "state": "FAILED", "home_leg": {"result": "HOME_UNREACHED"},
                "stations": [{"station": "obs_A1", "arrival_pose": {"x": 1}},
                             {"station": "obs_B1", "manager": {"last_fault": {"reason": "NAV_TIMEOUT"}}}]}))
            rows = [
                {"slot_id": "A1-L1-C1", "state": "OCCUPIED", "stations": ["obs_A1"],
                 "verification_w268": {"state": "MATCHED"}},
                {"slot_id": "A1-L1-C2", "state": "EMPTY", "stations": ["obs_A1"]},
                {"slot_id": "A1-L2-C1", "state": "UNKNOWN", "unknown_reason": "OCCLUDED"},
                {"slot_id": "A1-L2-C2", "state": "OCCUPIED",
                 "verification_w268": {"flags": ["WRONG_COLOR", "QR_UNREADABLE"]}},
            ]
            (task / "inventory.json").write_text(json.dumps({**identity, "slots": rows}))
            (task / "report.json").write_text(json.dumps({**identity, "state": "FAILED"}))
            first = brief(run, task, "RESTFUL_WITHOUT_OWNER")
            self.assertEqual(first["counts"], dict(correct=1, wrong=1, abnormal=1,
                                                  empty=1, unobserved=12))
            self.assertEqual(first["arrived"], ["obs_A1"])
            before = (task / "acceptance_brief.json").read_bytes()
            with patch("evidence.emit", side_effect=OSError("forced Collector failure")):
                self.assertEqual(main(run, run.name, Path(folder) / "out"), 1)
            fallback = json.loads((run / "collector_fallback" / task.name /
                                   "acceptance_brief.json").read_text(encoding="utf-8"))
            self.assertEqual(fallback["report_status"], "FAILED")
            self.assertEqual(fallback["home"], "HOME_UNREACHED")
            self.assertEqual(fallback["skipped"], {"obs_B1": "NAV_TIMEOUT"})
            self.assertEqual((task / "acceptance_brief.json").read_bytes(), before)


class MissionFailureTest(unittest.TestCase):
    def test_all_observation_goals_failed_but_home_still_runs(self):
        route = small_route()
        failures = {row["name"]: ["FAIL"] for row in route["stations"]}
        driver = SimDriver({"nav": failures})
        policy = fast_policy(nav__max_attempts=1, faults__max_consecutive=5)
        with TemporaryDirectory() as folder:
            result = MissionEngine(route, Path(folder), policy=policy, driver=driver).run()
        self.assertEqual(result["state"], "FAILED")
        self.assertEqual(result["manager"]["completed"], [])
        self.assertEqual(len(result["manager"]["failed"]), 4)
        self.assertTrue(result["home_leg"]["ok"])


class RoundSceneTest(unittest.TestCase):
    def test_preview_matches_prepared_assets(self):
        planned = preview("qr-random", 3)
        self.assertEqual(planned, preview("qr-random", 3))
        self.assertIn(len(planned["changes"]), (1, 2))
        with TemporaryDirectory() as folder:
            derived = Path(folder)
            world, models = prepare(derived, 3)
            self.assertEqual(json.loads((derived / "round_scene.json").read_text()), planned)
            for row in planned["changes"]:
                name = f"w268_bin_{row['identity'].split('-')[1]}_round"
                self.assertIn(f"model://{name}", world.read_text(encoding="utf-8"))
                self.assertTrue((models / name / "model.sdf").is_file())
                self.assertNotEqual(row["actual"], row["expected"])


if __name__ == "__main__":
    unittest.main()


"""W2.71-01 module ownership, forwarding-shim compatibility, and frontend entry tests."""
import importlib.util
from pathlib import Path
import sys
import unittest

REPO = Path(__file__).resolve().parent

SHIM_PAIRS = (
    ("modules/stop_integration/candidate_8848/backend/src/stop_submission.py", "modules/stop_probe/stop_submission.py"),
    ("modules/patrol_integration/integration/vendor/ai_task/task_parser.py", "modules/ros_telemetry/integration/vendor/ai_task/task_parser.py"),
    ("modules/patrol_integration/integration/vendor/ai_task/task_planner.py", "modules/ros_telemetry/integration/vendor/ai_task/task_planner.py"),
    ("modules/patrol_integration/integration/vendor/gamepad/gamepad_actions.py", "modules/ros_telemetry/integration/vendor/gamepad/gamepad_actions.py"),
    ("modules/patrol_integration/integration/vendor/gamepad/joy_bridge.py", "modules/ros_telemetry/integration/vendor/gamepad/joy_bridge.py"),
    ("modules/patrol_integration/integration/vendor/gamepad/usb_status.py", "modules/ros_telemetry/integration/vendor/gamepad/usb_status.py"),
    ("modules/patrol_integration/integration/host/driver_c5.py", "modules/ros_telemetry/integration/host/driver_c5.py"),
    ("modules/patrol_integration/integration/host/legacy/c6_collector_provisional.py", "modules/ros_telemetry/integration/host/legacy/c6_collector_provisional.py"),
    ("modules/workbench_runtime/authorization.py", "modules/control_validation/authorization.py"),
    ("modules/workbench_runtime/console_state.py", "modules/control_validation/console_state.py"),
    ("modules/workbench_runtime/motion_recovery.py", "modules/control_validation/motion_recovery.py"),
    ("modules/workbench_runtime/patrol_entry.py", "modules/control_validation/patrol_entry.py"),
    ("modules/workbench_runtime/planner.py", "modules/control_validation/planner.py"),
    ("modules/workbench_runtime/readonly12.py", "modules/control_validation/readonly12.py"),
    ("modules/workbench_runtime/stop_budget.py", "modules/control_validation/stop_budget.py"),
    ("modules/workbench_runtime/target_monitor.py", "modules/control_validation/target_monitor.py"),
    ("modules/workbench_runtime/viewpoints.py", "modules/control_validation/viewpoints.py"),
)


def _load(name: str, rel: str):
    path = REPO / rel
    spec = importlib.util.spec_from_file_location(name, path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


class ModuleOwnershipTests(unittest.TestCase):
    def test_all_canonical_owners_and_shims_exist_and_are_thin(self):
        for owner_rel, shim_rel in SHIM_PAIRS:
            owner_p = REPO / owner_rel
            shim_p = REPO / shim_rel
            self.assertTrue(owner_p.is_file(), f"Missing canonical owner: {owner_rel}")
            self.assertTrue(shim_p.is_file(), f"Missing compat shim: {shim_rel}")
            shim_text = shim_p.read_text(encoding="utf-8")
            self.assertIn("W2.71-01 compatibility forwarding shim", shim_text)
            self.assertIn(owner_rel, shim_text)
            self.assertLessEqual(len(shim_text.splitlines()), 20)

    def test_pure_python_shims_forward_exact_canonical_symbols(self):
        # Standalone pure-Python shims load directly without ROS 2 or extra sys.path entries
        pure_pairs = (
            ("modules/patrol_integration/integration/vendor/ai_task/task_parser.py", "modules/ros_telemetry/integration/vendor/ai_task/task_parser.py"),
            ("modules/patrol_integration/integration/vendor/ai_task/task_planner.py", "modules/ros_telemetry/integration/vendor/ai_task/task_planner.py"),
            ("modules/patrol_integration/integration/vendor/gamepad/gamepad_actions.py", "modules/ros_telemetry/integration/vendor/gamepad/gamepad_actions.py"),
            ("modules/patrol_integration/integration/vendor/gamepad/usb_status.py", "modules/ros_telemetry/integration/vendor/gamepad/usb_status.py"),
            ("modules/patrol_integration/integration/host/driver_c5.py", "modules/ros_telemetry/integration/host/driver_c5.py"),
        )
        for idx, (owner_rel, shim_rel) in enumerate(pure_pairs):
            with self.subTest(shim=shim_rel):
                shim_mod = _load(f"_test_shim_{idx}", shim_rel)
                canonical = getattr(shim_mod, "_MOD", None)
                self.assertIsNotNone(canonical)
                self.assertEqual(Path(canonical.__file__).resolve(), (REPO / owner_rel).resolve())
                exported = [k for k in vars(canonical) if not k.startswith("_")]
                self.assertTrue(len(exported) > 0, f"No public symbols in {owner_rel}")
                for sym in exported[:10]:
                    self.assertIs(getattr(shim_mod, sym), getattr(canonical, sym))

        # Sibling-import shim: stop_submission under caller's sibling directory
        sibling_dir = str(REPO / "modules/stop_integration/candidate_8848/backend/src")
        sys.path.insert(0, sibling_dir)
        try:
            shim_mod = _load("_test_shim_stop_sub", "modules/stop_probe/stop_submission.py")
            canonical = getattr(shim_mod, "_MOD", None)
            self.assertEqual(
                Path(canonical.__file__).resolve(),
                (REPO / "modules/stop_integration/candidate_8848/backend/src/stop_submission.py").resolve(),
            )
            exported = [k for k in vars(canonical) if not k.startswith("_")]
            self.assertTrue(len(exported) > 0)
            for sym in exported:
                self.assertIs(getattr(shim_mod, sym), getattr(canonical, sym))
        finally:
            if sibling_dir in sys.path:
                sys.path.remove(sibling_dir)

    def test_official_frontend_app_js_entries_exist(self):
        official = (
            "frontend/session/static/app.js",
            "frontend/workbench/static/app.js",
            "modules/mission_manager/web/static/app.js",
        )
        for rel in official:
            p = REPO / rel
            self.assertTrue(p.is_file(), f"Missing official frontend entry: {rel}")
            self.assertGreater(p.stat().st_size, 1024)


if __name__ == "__main__":
    unittest.main()

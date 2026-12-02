"""Offline import and method binding checks; no socket or ROS calls."""
import os
from pathlib import Path
import sys
import unittest
from unittest.mock import patch

HERE = Path(__file__).resolve().parent
HOST = HERE / 'artifacts/w2_67_25/host'
ROOT = HERE
os.environ['W26725_SOURCE_ROOT'] = 'invalid-external-source-must-be-ignored'
sys.path.insert(0, str(HOST))
import gateway_candidate as gateway
from admission import Admission
import support


class BindingTests(unittest.TestCase):
    def test_real_start_entry_passes_the_gated_handler_to_the_server(self):
        baseline = gateway.previous.previous.baseline
        with patch.object(baseline, 'main') as serve, patch.object(baseline, 'Handler'), \
                patch.object(gateway.previous, 'Handler'), patch.object(gateway.base, 'Workbench'):
            gateway.main('/tmp/demo-run')
            serve.assert_called_once_with('/tmp/demo-run')
            self.assertIs(baseline.Handler, gateway.Handler)
            self.assertIs(gateway.base.Workbench, gateway.AdmissionWorkbench)

    def test_admission_and_patched_map_backend_are_both_bound(self):
        bench = gateway.AdmissionWorkbench
        self.assertTrue(issubclass(bench, Admission))
        self.assertIs(bench.manual_confirm, gateway.patched_backend.Workbench.manual_confirm)
        self.assertIn('map_navigation_admission', bench.manual_confirm.__code__.co_names)
        self.assertIs(bench.task_patrol_start, Admission.task_patrol_start)
        self.assertIs(bench.ai_start, Admission.ai_start)

    def test_stop_comes_from_existing_backend(self):
        bench = gateway.AdmissionWorkbench
        self.assertIs(bench.stop, gateway.patched_backend.Workbench.stop)

    def test_gateway_imports_and_source_root_stay_in_candidate(self):
        self.assertEqual(support.PROJECT, HERE)
        for module in (gateway, gateway.previous, gateway.base, gateway.patched_backend, support):
            self.assertTrue(Path(module.__file__).resolve().is_relative_to(HERE), module.__file__)


if __name__ == '__main__':
    unittest.main(verbosity=2)

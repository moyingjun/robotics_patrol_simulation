"""Offline import and method binding checks; no socket or ROS calls."""
import os
from pathlib import Path
import sys
import subprocess
import unittest
from unittest.mock import patch

HERE = Path(__file__).resolve().parent
HOST = HERE / 'modules/reporting/host'
ROOT = HERE
os.environ['W26725_SOURCE_ROOT'] = 'invalid-external-source-must-be-ignored'
sys.path.insert(0, str(HOST))
import gateway_candidate as gateway
from admission import Admission
import support


class BindingTests(unittest.TestCase):
    def test_real_start_entry_passes_the_gated_handler_to_the_server(self):
        baseline = gateway.previous.previous.baseline
        handler = baseline.Handler
        workbench = gateway.base.Workbench
        with patch.object(baseline, 'serve') as serve:
            gateway.main('/tmp/demo-run')
            serve.assert_called_once_with(
                '/tmp/demo-run', handler_class=gateway.Handler,
                workbench_factory=gateway.AdmissionWorkbench)
        self.assertIs(baseline.Handler, handler)
        self.assertIs(gateway.base.Workbench, workbench)

    def test_server_binds_run_specific_handler_without_modifying_route_class(self):
        baseline = gateway.previous.previous.baseline
        factory = unittest.mock.Mock()
        bench = factory.return_value
        bench.run.name = 'demo-run'
        with patch.object(baseline, 'install') as install, \
                patch.object(baseline, 'Thread') as thread, \
                patch.object(baseline, 'ThreadingHTTPServer') as http:
            baseline.serve('/tmp/demo-run', handler_class=gateway.Handler,
                           workbench_factory=factory)
        factory.assert_called_once_with(Path('/tmp/demo-run'))
        handler = http.call_args.args[1]
        self.assertIs(handler.__base__, gateway.Handler)
        self.assertIs(handler.bench, bench)
        self.assertNotIn('bench', gateway.Handler.__dict__)
        install.assert_called_once_with(handler)
        self.assertEqual(thread.call_count, 3)
        http.return_value.__enter__.return_value.serve_forever.assert_called_once()

    def test_admission_and_shared_patrol_backend_are_both_bound(self):
        bench = gateway.AdmissionWorkbench
        self.assertTrue(issubclass(bench, Admission))
        self.assertIs(bench.manual_confirm, gateway.patrol_backend.Workbench.manual_confirm)
        self.assertIn('map_navigation_admission', bench.manual_confirm.__code__.co_names)
        self.assertIs(bench.map_navigation_admission, Admission.map_navigation_admission)
        self.assertIs(bench.task_patrol_start, Admission.task_patrol_start)
        self.assertIs(bench.ai_start, Admission.ai_start)

    def test_stop_comes_from_existing_backend(self):
        bench = gateway.AdmissionWorkbench
        self.assertIs(bench.stop, gateway.patrol_backend.Workbench.stop)

    def test_gateway_imports_and_source_root_stay_in_candidate(self):
        self.assertEqual(support.PROJECT, HERE)
        for module in (gateway, gateway.previous, gateway.base, gateway.patrol_backend, support):
            self.assertTrue(Path(module.__file__).resolve().is_relative_to(HERE), module.__file__)


class WorkbenchCompatibilityTests(unittest.TestCase):
    def test_legacy_static_assets_over_loopback_http(self):
        # The historical gateway has its own sibling imports. Exercise it in
        # the fresh interpreter its real launcher uses.
        probe = """
import runpy
from http.server import ThreadingHTTPServer
from pathlib import Path
from threading import Thread
from urllib.request import Request, urlopen

module = runpy.run_path('modules/ros_telemetry/integration/host/server.py')
with ThreadingHTTPServer(('127.0.0.1', 0), module['Handler']) as server:
    Thread(target=server.serve_forever, daemon=True).start()
    try:
        for name in ('gamepad.js', 'region-selection.js', 'telemetry.js'):
            request = Request(
                f'http://127.0.0.1:{server.server_port}/static/{name}',
                headers={'Host': f'127.0.0.1:{module["PORT"]}'})
            with urlopen(request, timeout=5) as response:
                assert response.status == 200
                assert response.headers.get_content_type() == 'text/javascript'
                assert response.headers.get_content_charset() == 'utf-8'
                assert response.read() == (Path('frontend/workbench/static') / name).read_bytes()
    finally:
        server.shutdown()
"""
        subprocess.run([sys.executable, '-B', '-c', probe], cwd=HERE,
                       timeout=15, check=True)

    def test_windows_wrappers_keep_launch_and_exit_contract(self):
        invocations = {
            'start_demo.cmd': 'wsl.exe -d Ubuntu-24.04 -e python3 -B serve_session.py "%demo_scene%" --open-browser',
            'stop_demo.cmd': 'wsl.exe -d Ubuntu-24.04 -e bash stop_session.sh',
        }
        for filename, command in invocations.items():
            with self.subTest(filename=filename):
                lines = (HERE / filename).read_text(encoding='utf8').splitlines()
                sequence = ['pushd "%~dp0" || exit /b 1', command,
                            'set "demo_rc=%errorlevel%"', 'popd', 'exit /b %demo_rc%']
                self.assertEqual(sorted(lines.index(item) for item in sequence),
                                 [lines.index(item) for item in sequence])
                self.assertEqual(lines[lines.index(command) + 1], sequence[2])


if __name__ == '__main__':
    unittest.main(verbosity=2)

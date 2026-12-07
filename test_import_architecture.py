"""W2.71-02 Python import architecture, cwd/space-path, and ratchet gate tests."""
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

from tools.check_import_architecture import audit_repo

REPO = Path(__file__).resolve().parent


class ImportArchitectureTests(unittest.TestCase):
    def test_import_architecture_ratchet_and_zero_cycles(self):
        res = audit_repo(REPO)
        self.assertEqual(res["status"], "PASS", res)
        self.assertEqual(res["backend_sys_path_count"], 0)
        self.assertEqual(res["static_pkg_cycles"], [])

    def test_formal_preview_context_package_import_and_identity(self):
        from modules.patrol_integration.tools import formal_preview_context as fpc
        import modules.patrol_integration.integration.host.context as direct_ctx

        mod1 = fpc._host_module()
        mod2 = fpc._host_module()
        self.assertIs(mod1, direct_ctx)
        self.assertIs(mod1, mod2)
        self.assertIs(sys.modules[fpc._HOST_MODULE_NAME], direct_ctx)

    def test_subprocess_independent_imports_across_cwd_and_spaces_path(self):
        env = dict(os.environ, PYTHONPATH=str(REPO), PYTHONDONTWRITEBYTECODE="1")
        code = (
            "from modules.navigation_preview.gt_tail import complete_rows; "
            "from modules.patrol_integration.integration.host.acceptance_brief import brief; "
            "from modules.warehouse_scenarios.round_stock import validate_edit; "
            "from modules.warehouse_scenarios.round_scene import preview; "
            "from modules.patrol_integration.tools.formal_preview_context import _host_module; "
            "assert _host_module() is _host_module(); "
            "print('IMPORT_OK')"
        )
        with tempfile.TemporaryDirectory() as tmp:
            spaced = Path(tmp) / "dir with spaces"
            spaced.mkdir()
            proc = subprocess.run(
                [sys.executable, "-B", "-c", code],
                cwd=spaced,
                env=env,
                capture_output=True,
                text=True,
                timeout=15,
            )
            self.assertEqual(proc.returncode, 0, proc.stderr)
            self.assertEqual(proc.stdout.strip(), "IMPORT_OK")

    def test_serve_session_help_from_different_cwd(self):
        with tempfile.TemporaryDirectory() as tmp:
            spaced = Path(tmp) / "cwd with spaces"
            spaced.mkdir()
            proc = subprocess.run(
                [sys.executable, "-B", str(REPO / "serve_session.py"), "--help"],
                cwd=spaced,
                capture_output=True,
                text=True,
                timeout=15,
            )
            self.assertEqual(proc.returncode, 0, proc.stderr)
            self.assertIn("--port", proc.stdout)


if __name__ == "__main__":
    unittest.main()

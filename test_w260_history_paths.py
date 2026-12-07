"""Offline regressions for W2.60 archive routing and write isolation."""
import importlib.util
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

spec = importlib.util.spec_from_file_location(
    "w260_history_paths", Path(__file__).parent / "modules/mission_manager/tools/history_paths.py")
paths = importlib.util.module_from_spec(spec)
spec.loader.exec_module(paths)


class HistoryPathTest(unittest.TestCase):
    def test_archive_sources_and_working_copy_are_distinct(self):
        with TemporaryDirectory() as folder:
            base = Path(folder).resolve()
            archive = base / "archive"
            canonical = archive / "canonical"
            fallback = archive / "prior" / paths.REUSED_ID
            working = base / "working-copy"
            known = "w260r1_breaker_20261122_141740"
            (canonical / known).mkdir(parents=True)
            fallback.mkdir(parents=True)
            with patch.multiple(paths, ARCHIVE=archive, CANONICAL=canonical,
                                REUSED=fallback, WORKING=working):
                self.assertEqual(paths.archive_run(known), canonical / known)
                self.assertEqual(paths.archive_run(paths.REUSED_ID), fallback)
                self.assertEqual(set(paths.archive_runs()), {canonical / known, fallback})
                self.assertIsNone(paths.archive_run("../archive"))
                with self.assertRaises(ValueError):
                    paths.resume_run(paths.REUSED_ID)
                copy = working / paths.REUSED_ID
                checkpoint = copy / "manager/mission_state.json"
                checkpoint.parent.mkdir(parents=True)
                checkpoint.write_text("{}", encoding="utf8")
                self.assertEqual(paths.resume_run(paths.REUSED_ID), copy)
                for blocked in (fallback, canonical, copy, base / "runs"):
                    with self.assertRaises(ValueError):
                        paths.score_output(fallback, blocked / "new.json")
                output = base / "output/new.json"
                self.assertEqual(paths.score_output(fallback, output), output)


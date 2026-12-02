"""Offline R2 archive and R3 report regression cases."""
import json
from pathlib import Path
import shutil
import sys
import tempfile
import unittest

from collector_fixtures import build, RUN, TASK

sys.path.insert(0, str(Path(__file__).resolve().parent / 'artifacts/w2_67_25/host'))
from report_handoff import main


def receipt(archive, state='FINISHED'):
    (archive / 'launcher_result.json').write_text(json.dumps({
        'run_id': RUN, 'state': state, 'dest': str(archive),
        'exit_code': 0 if state == 'FINISHED' else 14,
    }), encoding='utf-8')


class CollectorHandoff(unittest.TestCase):
    def check_report(self, archive, target, expected):
        self.assertEqual(main(archive, RUN, target), 0)
        manifest = json.loads((target / RUN / 'manifest.json').read_text(encoding='utf-8'))
        self.assertEqual((manifest['run_id'], manifest['status']), (RUN, expected))
        self.assertTrue((target / RUN / 'report_zh.md').is_file())

    def test_finished_is_independent_of_task_verdict(self):
        cases = {
            'complete_clean': 'COMPLETE', 'partial_stopped': 'PARTIAL',
            'navigation_failure_missing_evidence': 'FAILED',
            'missing_evidence_only': 'INCOMPLETE_RECORDS',
        }
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            for case, expected in cases.items():
                with self.subTest(case=case):
                    archive = build(root, case)
                    receipt(archive)
                    self.check_report(archive, root / case / 'reports', expected)
            receipt(archive, 'FAILED')
            self.check_report(archive, root / 'failed_launcher', 'FAILED')
            self.assertEqual(main(archive, 'wrong-run', root / 'wrong'), 1)

    def test_partial_does_not_mask_missing_home_in_another_task(self):
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            archive = build(root, 'partial_stopped')
            receipt(archive)
            another = 'b' * 32
            task = archive / 'tasks' / another
            shutil.copytree(archive / 'tasks' / TASK, task)
            for name in ('report.json', 'inventory.json', 'engine_summary.json'):
                path = task / name
                row = json.loads(path.read_text(encoding='utf-8'))
                row['task_id'] = another
                path.write_text(json.dumps(row), encoding='utf-8')
            (task / 'patrol/leg_02_HOME.json').unlink()
            self.check_report(archive, root / 'reports', 'INCOMPLETE_RECORDS')


if __name__ == '__main__':
    unittest.main()

"""Offline R2 archive and R3 report regression cases."""
import json
from pathlib import Path
import shutil
import sys
import tempfile
import unittest
from unittest.mock import patch

from collector_fixtures import build, RUN, TASK

sys.path.insert(0, str(Path(__file__).resolve().parent / 'modules/reporting/host'))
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


    def test_stop_without_quiet_window_and_cleanup_without_process_list(self):
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            archive = build(root, 'complete_clean')
            receipt(archive)
            stop = archive / 'control/cancel_result.json'
            clean_stop = stop.read_text(encoding='utf-8')
            row = json.loads(clean_stop)
            del row['quiet']
            stop.write_text(json.dumps(row), encoding='utf-8')
            self.check_report(archive, root / 'no_quiet', 'INCOMPLETE_RECORDS')
            stop.write_text(clean_stop, encoding='utf-8')
            (archive / 'cleanup.json').write_text(json.dumps({'run_id': RUN}), encoding='utf-8')
            self.check_report(archive, root / 'no_process_list', 'INCOMPLETE_RECORDS')

    def test_publish_failure_preserves_existing_report_and_permits_retry(self):
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            archive = build(root, 'complete_clean')
            receipt(archive)
            photo = archive / 'patrol/raw' / f'{TASK}_obs_A1_01_001.jpg'
            photo.parent.mkdir(parents=True)
            photo.write_bytes(b'fixture photo')
            out = root / 'reports'
            with patch('shutil.copyfile', side_effect=OSError('photo copy failed')):
                self.assertEqual(main(archive, RUN, out), 1)
            self.assertEqual(list(out.iterdir()), [])
            with patch('readable_report.render_documents', side_effect=OSError('write failed')):
                self.assertEqual(main(archive, RUN, out), 1)
            self.assertEqual(list(out.iterdir()), [])
            self.check_report(archive, out, 'COMPLETE')
            report = out / RUN / 'report_zh.md'
            before = report.read_bytes()
            self.assertEqual(main(archive, RUN, out), 1)
            self.assertEqual(report.read_bytes(), before)
            self.assertEqual(main(root / 'missing', RUN, out), 1)

    def test_home_event_and_skip_are_bound_to_task(self):
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            archive = build(root, 'partial_stopped')
            receipt(archive)
            task = archive / 'tasks' / TASK
            (task / 'patrol/leg_02_HOME.json').unlink()
            journal = task / 'manager/manager_events.jsonl'
            with journal.open('a', encoding='utf-8') as stream:
                for row in (
                    {'event': 'STATION_SKIPPED', 'station': 'obs_B1', 'reason': 'blocked aisle'},
                    {'event': 'NAV_RECOVERY', 'station': 'obs_A1', 'attempt': 2},
                    {'event': 'HOME_RESULT', 'task_id': 'b' * 32, 'success': True},
                ):
                    stream.write(json.dumps(row) + '\n')
            self.check_report(archive, root / 'other_task', 'INCOMPLETE_RECORDS')
            with journal.open('a', encoding='utf-8') as stream:
                stream.write(json.dumps({'event': 'HOME_RESULT', 'task_id': TASK,
                                         'result': 'HOME_REACHED'}) + '\n')
            self.check_report(archive, root / 'partial', 'PARTIAL')
            report = (root / 'partial' / RUN / 'report_zh.md').read_text(encoding='utf-8')
            self.assertIn('blocked aisle', report)
            self.assertIn('导航恢复', report)
            with journal.open('a', encoding='utf-8') as stream:
                stream.write(json.dumps({'event': 'HOME_RESULT', 'result': 'HOME_UNREACHED'}) + '\n')
            self.check_report(archive, root / 'home_failed', 'FAILED')

    def test_protected_archive_blocks_writes_and_redirects_fallback(self):
        import os
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            protected = root / 'protected_archive'
            archive = build(protected, 'complete_clean')
            original_dest = '/mnt/c/historical/original/' + RUN
            (archive / 'launcher_result.json').write_text(json.dumps({
                'run_id': RUN, 'state': 'FINISHED', 'dest': original_dest, 'exit_code': 0,
            }), encoding='utf-8')
            out = root / 'isolated_out'
            with patch.dict(os.environ, {'REPORT_HANDOFF_READONLY_ROOTS': str(protected)}):
                # Output inside protected archive is refused
                self.assertEqual(main(archive, RUN, protected / 'bad_out', expected_dest=original_dest), 1)
                self.assertFalse((protected / 'bad_out').exists())
                # Relocated historical run succeeds into independent output
                self.assertEqual(main(archive, RUN, out, expected_dest=original_dest), 0)
                self.assertTrue((out / RUN / 'report_zh.md').is_file())
                # On Collector failure, fallback writes to independent output, NEVER into protected archive
                fb_out = root / 'isolated_fb'
                with patch('evidence.emit', side_effect=OSError('simulated emit failure')):
                    self.assertEqual(main(archive, RUN, fb_out, expected_dest=original_dest), 1)
                self.assertFalse((archive / 'collector_fallback').exists())
                self.assertTrue((fb_out / RUN / 'collector_fallback' / 'report_zh.md').is_file())


if __name__ == '__main__':
    unittest.main()

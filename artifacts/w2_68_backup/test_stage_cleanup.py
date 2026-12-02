"""Execute the candidate stage main with stubbed I/O and processes, never ROS."""
import ast
from pathlib import Path
from types import SimpleNamespace
import os
import subprocess
import unittest
from unittest.mock import Mock

ROOT = Path(__file__).resolve().parent
STAGE = ROOT / 'artifacts/w2_67_17_b/integration/host/w267_17_b_stage.py'


class FakePath:
    def __init__(self, value): self.value = str(value)
    def __truediv__(self, value): return FakePath(self.value + '/' + str(value))
    @property
    def name(self): return self.value.rsplit('/', 1)[-1]
    def mkdir(self, **kwargs): pass
    def is_file(self): return self.name == 'stop_worker_ready.json'


class LockHandle:
    def __init__(self, events): self.events = events
    def __enter__(self): self.events.append('lock_enter'); return self
    def __exit__(self, *args): self.events.append('lock_exit')


class StageMainTests(unittest.TestCase):
    def exercise(self, fail_bringup=False, fail_ss=False):
        events, documents = [], {}
        class Cycle:
            def __init__(self, *args): self.log = SimpleNamespace(close=lambda: events.append('log_close'))
            def bringup(self):
                events.append('bringup')
                if fail_bringup: raise RuntimeError('fixture failure')
            def wait(self, *args): pass
            def record(self, event, **kwargs): events.append(event)
            def stop_stack(self): events.append('stop')
            def cleanup(self): events.append('cleanup'); return []
        def check_output(*args, **kwargs):
            if fail_ss: raise OSError('fixture ss unavailable')
            return ''
        tree = ast.parse(STAGE.read_text(encoding='utf8'))
        node = next(n for n in tree.body if isinstance(n, ast.FunctionDef) and n.name == 'main')
        namespace = {
            'os': SimpleNamespace(environ={'W260_RUN_ID': 'test_run', 'GZ_PARTITION': 'test_run'}),
            'tempfile': SimpleNamespace(mkdtemp=lambda **kw: '/tmp/test'), 'Path': FakePath,
            'LOCK': SimpleNamespace(open=lambda mode: LockHandle(events)),
            'fcntl': SimpleNamespace(LOCK_EX=1, LOCK_NB=2, flock=lambda *args: events.append('flock')),
            'StageRun': Cycle, 'current_status': lambda run: {'state': 'STANDBY'},
            'atomic_json': lambda path, data: documents.update({path.name: data}),
            'monotonic': lambda: 1.0, 'acceptance': lambda *args: events.append('acceptance'),
            'subprocess': SimpleNamespace(check_output=check_output, SubprocessError=subprocess.SubprocessError),
            'shutil': SimpleNamespace(copytree=lambda *a, **k: events.append('copy'),
                rmtree=lambda *a: events.append('remove'), ignore_patterns=lambda *a: None),
        }
        exec(compile(ast.fix_missing_locations(ast.Module(body=[node], type_ignores=[])), str(STAGE), 'exec'), namespace)
        return namespace['main']('test_run', FakePath('/dest')), events, documents

    def test_normal_and_bringup_exception_release_after_cleanup(self):
        for fail in (False, True):
            with self.subTest(fail=fail):
                code, events, docs = self.exercise(fail_bringup=fail)
                self.assertEqual(code, int(fail))
                self.assertLess(events.index('stop'), events.index('cleanup'))
                self.assertLess(events.index('cleanup'), events.index('lock_exit'))
                self.assertEqual(docs['cleanup.json']['run_id'], 'test_run')
                self.assertTrue(docs['cleanup.json']['lock_released_and_reacquired'])

    def test_missing_listener_tool_does_not_skip_cleanup(self):
        code, events, docs = self.exercise(fail_ss=True)
        self.assertEqual(code, 1)
        self.assertIn('cleanup', events)
        self.assertLess(events.index('cleanup'), events.index('lock_exit'))
        self.assertIn('listener inspection failed', docs['cleanup.json']['failure'])


if __name__ == '__main__': unittest.main(verbosity=2)

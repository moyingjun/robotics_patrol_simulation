"""Test the isolated arbiter's actual ownership function with fake /proc data."""
import ast
import io
from pathlib import Path
from types import SimpleNamespace
import unittest

ROOT = Path(__file__).resolve().parent
ARBITER = ROOT / 'artifacts/w2_67_17_b/integration/host/w267_16_arbiter.py'


class Ownership(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        tree = ast.parse(ARBITER.read_text(encoding='utf8'))
        obj = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == 'MapIO')
        method = next(n for n in obj.body if isinstance(n, ast.FunctionDef) and n.name == 'owns_stack_lock')
        cls.code = compile(ast.fix_missing_locations(ast.Module(body=[method], type_ignores=[])), str(ARBITER), 'exec')

    def owns(self, *, entry='w267_17_b_stage.py', run='r1', start='100', same=True, locked=True):
        def proc(path):
            if path.endswith('/cmdline'):
                return SimpleNamespace(read_bytes=lambda: f'python3\0/candidate/{entry}\0{run}\0/dest\0'.encode())
            return SimpleNamespace(stat=lambda: 'inode' if same else 'other')
        def flock(*args):
            if locked: raise BlockingIOError
        env = {'Path': proc, 'process_start': lambda pid: start,
               'LOCK': SimpleNamespace(stat=lambda: 'inode', open=lambda mode: io.BytesIO()),
               'fcntl': SimpleNamespace(LOCK_EX=2, LOCK_NB=4, flock=flock),
               'os': SimpleNamespace(path=SimpleNamespace(samestat=lambda a, b: a == b))}
        exec(self.code, env)
        return env['owns_stack_lock'](SimpleNamespace(run=Path('r1'),
            meta={'pid': 17, 'supervisor_start': '100', 'lock_fd': 3}))

    def test_valid_supervisor_and_lock(self): self.assertTrue(self.owns())

    def test_rejects_wrong_identity(self):
        for options in ({'entry': 'supervisor.py'}, {'run': 'other'},
                        {'start': 'different'}, {'same': False}, {'locked': False}):
            with self.subTest(options=options): self.assertFalse(self.owns(**options))


if __name__ == '__main__': unittest.main(verbosity=2)

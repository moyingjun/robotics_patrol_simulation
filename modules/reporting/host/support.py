"""Local candidate paths and bounded JSON helpers. No ROS or motion imports."""
import importlib.util
import json
import os
from pathlib import Path
import re
import sys
from uuid import uuid4

ROUND = Path(__file__).resolve().parents[1]
PROJECT = ROUND.parents[1].resolve()
ARTIFACTS = PROJECT / 'modules'
BASE_HOST = ARTIFACTS / 'patrol_integration/integration/host'
TASK_ID = re.compile(r'[0-9a-f]{32}')
RUN_ID = re.compile(r'[A-Za-z0-9_-]{1,120}')


def load_module(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    if spec is None or spec.loader is None:
        raise RuntimeError(f'No module at {path}')
    module = importlib.util.module_from_spec(spec)
    sys.modules[name] = module
    spec.loader.exec_module(module)
    return module


def number(value):
    from math import isfinite
    return type(value) in (int, float) and abs(value) < 1e30 and isfinite(value)


def obj(value):
    return value if isinstance(value, dict) else {}


def read(path, limit=16 * 1024 * 1024):
    try:
        with Path(path).open('rb') as stream:
            raw = stream.read(limit + 1)
        return obj(json.loads(raw)) if len(raw) <= limit else {}
    except (OSError, ValueError, RecursionError):
        return {}


def last_row(path, limit=64 * 1024):
    """Only read complete trailing lines; never replay entire ROS/vision streams."""
    try:
        with Path(path).open('rb') as stream:
            end = stream.seek(0, os.SEEK_END)
            offset = max(0, end - limit)
            stream.seek(offset)
            lines = stream.read(limit).split(b'\n')[:-1]
        for line in reversed(lines[1:] if offset else lines):
            if line.strip():
                return obj(json.loads(line))
    except (OSError, ValueError, RecursionError):
        pass
    return {}


def stamp(path):
    try:
        return Path(path).stat().st_mtime
    except OSError:
        return None


def write_new(path, value):
    """Publish a new JSON document atomically; never replace an existing one."""
    path = Path(path)
    tmp = path.with_name('.' + path.name + '.' + uuid4().hex + '.tmp')
    try:
        with tmp.open('x', encoding='utf-8', newline='\n') as stream:
            json.dump(value, stream, ensure_ascii=False, allow_nan=False, indent=2)
            stream.write('\n')
        os.link(tmp, path)
    finally:
        tmp.unlink(missing_ok=True)


def task_path(run, task_id):
    if not isinstance(task_id, str) or not TASK_ID.fullmatch(task_id):
        raise ValueError('invalid task_id')
    path = run / 'tasks' / task_id
    # The regex already forbids separators; resolve only to reject a redirect.
    if path.resolve().parent != (run / 'tasks').resolve():
        raise ValueError('task evidence must not redirect outside its run')
    return path

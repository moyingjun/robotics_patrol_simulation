#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""W2.60 warehouse console (W2.57 console + mission-manager panel) — server.

A thin supervisor + monitor over the proven W2.57 stack.  It does NOT run Nav2,
the vision node or the inventory algorithm itself; it starts the W2.60 entry
point (`ready/run_w260_live.sh`), stops it through the launcher's graded
teardown (`touch /tmp/w260_stop`), pauses it with `/tmp/w260_pause`, and shows
live data read from the run directory / TF trace / vision HTTP endpoint /
the manager's own state file.

W2.60 additions (everything else is the W2.57 console, unchanged)
  GET  /api/manager          mission-manager snapshot: phase, per-station
                             state + retry counts, fault list + reasons,
                             recovery state, checkpoint & journal health
  POST /api/mission/pause    {"paused":true|false} -> /tmp/w260_pause
  POST /api/mission/resume   {"run_id": "<interrupted run>"} -> relaunch the
                             stack with W260_RESUME_RUN (checkpoint resume)

Endpoints
  GET  /                     static console (static/index.html)
  GET  /style.css /app.js    static assets
  GET  /api/state            aggregated live state (map meta, robot, mission,
                             processes, vision summary, inventory, last run,
                             manager)
  GET  /api/log?run=&since=  merged task log (console + launcher + patrol events
                             + manager journal)
  GET  /api/route            patrol route + map meta + slot ids
  GET  /api/map.png          SLAM map PNG (A3 artifact, read-only)
  GET  /api/camera.mjpg      proxy of the vision node MJPEG stream (real frames)
  GET  /api/health
  POST /api/mission/start    {"scenario":"SCN-A"} -> launches the real stack
  POST /api/mission/stop     touches /tmp/w260_stop (graded teardown)
  POST /api/inventory/refresh {"run": optional} -> recomputes inventory from the
                             run's real vision records with w257_inventory.py

No simulated data: every number comes from the running stack or its run files.
"""
from __future__ import annotations

import argparse
import json
import os
import re
import struct
import subprocess
import sys
import threading
import time
import urllib.request
import zlib
from datetime import datetime
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, urlparse

HERE = Path(__file__).resolve().parent          # modules/mission_manager/web
W260 = HERE.parent
W257 = W260.parent / 'inventory_mapping'
sys.path.insert(0, str(W260 / "tools"))
from history_paths import archive_run, archive_runs, resume_run, valid_id

RUNS = W260 / 'runs'
STATIC = HERE / 'static'
STATE = HERE / 'state'
STATE.mkdir(exist_ok=True)
ACTIVE_FILE = STATE / 'console_state.json'
CONSOLE_LOG = STATE / 'console_events.jsonl'
LAUNCHER = W260 / 'ready' / 'run_w260_live.sh'
ROUTES = W257 / 'routes' / 'w257_patrol_slam.json'
SLAM_YAML = W257 / 'maps' / 'slam' / 'w257_slam_map.yaml'
SCENARIOS = ('SCN-A', 'SCN-B', 'SCN-C', 'SCN-D')
MAP_OFFSET = (2.6, 0.0)          # map = world + offset (A3 SLAM map)
STOP_FLAG = Path('/tmp/w260_stop')
PAUSE_FLAG = Path('/tmp/w260_pause')
VISION_PORT = int(os.environ.get('W260_VISION_PORT', '8800'))
PORT = int(os.environ.get('W260_CONSOLE_PORT', '8808'))
CONSOLE_STARTED = time.time()
LOCK = threading.Lock()


# --------------------------------------------------------------------------- #
# small helpers
# --------------------------------------------------------------------------- #
def load_json(path, default=None):
    try:
        return json.loads(Path(path).read_text(encoding='utf-8'))
    except Exception:
        return default


def write_json(path, obj):
    tmp = Path(str(path) + '.tmp')
    tmp.write_text(json.dumps(obj, ensure_ascii=False, indent=1), encoding='utf-8')
    tmp.replace(path)


def pid_alive(pid):
    try:
        pid = int(pid)
    except Exception:
        return False
    if pid <= 0:
        return False
    try:
        os.kill(pid, 0)
    except OSError:
        return False
    # A zombie still answers kill(pid, 0) but is dead for our purposes.  The
    # resumed launcher stays a zombie when nothing reaps it, which made the
    # console refuse every later start/resume with 409 (real-run fix, W2.60-R1).
    try:
        state = Path('/proc', str(pid), 'stat').read_text().rsplit(')', 1)[1].split()[0]
        if state == 'Z':
            return False
    except Exception:
        pass
    return True


# Stack executables are matched by exact argv element (basename), never by
# substring.  The previous substring scan matched the console's own helper
# commands (a grep/ps/pgrep argument list contains these names), every run's
# launcher and the ros2 daemon, which produced false 409s (W2.67-06 D4).
NAV2_EXES = {'controller_server', 'planner_server', 'smoother_server',
             'behavior_server', 'bt_navigator', 'waypoint_follower',
             'velocity_smoother', 'collision_monitor', 'amcl', 'map_server',
             'docking_server', 'route_server', 'nav2_container',
             'lifecycle_manager', 'lifecycle_manager_localization',
             'lifecycle_manager_navigation'}
TOOL_EXES = {'grep', 'egrep', 'fgrep', 'pgrep', 'pkill', 'kill', 'ps', 'rg',
             'awk', 'sed', 'tr', 'head', 'tail', 'cat'}
SHELL_EXES = {'bash', 'sh', 'dash', 'zsh'}
RUN_ENV_KEYS = ('W260_RUN_TOKEN', 'W260_RUN_ID', 'W260_RESUME_RUN')
STACK_PARTS = ('gazebo', 'nav2', 'launcher', 'patrol', 'mapping', 'vision')


def _proc_args(pid):
    raw = Path('/proc', str(pid), 'cmdline').read_bytes()
    return [a.decode('utf-8', 'ignore') for a in raw.split(b'\x00') if a]


def _proc_run_id(pid):
    """The W2.60 run id stamped into this process's environment, or None."""
    try:
        env = Path('/proc', str(pid), 'environ').read_bytes()
    except Exception:
        return None
    for item in env.split(b'\x00'):
        if b'=' not in item:
            continue
        k, v = item.split(b'=', 1)
        if k.decode('utf-8', 'ignore') in RUN_ENV_KEYS and v:
            return v.decode('utf-8', 'ignore')
    return None


def _scan_procs():
    """(aggregate flags, run_id -> set(parts)) from /proc, read-only."""
    flags = {'gazebo': False, 'nav2': False, 'vision': False,
             'patrol': False, 'launcher': False, 'mapping': False, 'ros': False}
    by_run = {}
    self_pid = os.getpid()
    try:
        entries = os.listdir('/proc')
    except Exception:
        return flags, by_run
    for name in entries:
        if not name.isdigit():
            continue
        pid = int(name)
        if pid == self_pid:
            continue
        try:
            args = _proc_args(pid)
        except Exception:
            continue
        if not args:
            continue
        # Gazebo rewrites its process title in place: /proc/<pid>/cmdline
        # starts with ONE space-joined string ("gz sim -s -r ..."), not a real
        # argv[0]. Split that title for matching only; other processes keep
        # their real argv, so `bash -lc '... gz sim ...'` never turns into a
        # fake Gazebo (D4).
        if len(args) == 1 and any(c.isspace() for c in args[0]):
            args = args[0].split()
        elif args[0].startswith('gz '):
            args = args[0].split() + args[1:]
        base = [os.path.basename(a) for a in args]
        is_shell = base[0] in SHELL_EXES
        if base[0] in TOOL_EXES:
            continue
        found = set()
        if is_shell:
            # A shell is our launcher only when its script name is an exact
            # argument; `bash -lc '<text mentioning run_w260_live.sh>'` is not.
            if 'run_w260_live.sh' in base:
                found.add('launcher')
            if 'run_w257_slam_map.sh' in base:
                found.add('mapping')
        else:
            if ((base[0] in ('gz_server', 'gz-sim-server'))
                    or (base[0] in ('gz', 'ruby') and 'sim' in args)):
                found.add('gazebo')
            if base[0] in NAV2_EXES or 'nav2_bringup' in base:
                found.add('nav2')
            if 'w257_vision_node.py' in base:
                found.add('vision')
            if 'w260_patrol_node.py' in base:
                found.add('patrol')
            # ros2 CLI activity, but the long-lived ros2 daemon is not a stack
            if 'ros2' in base and '_ros2_daemon' not in base:
                found.add('ros')
        if not found:
            continue
        rid = _proc_run_id(pid)
        if rid:
            by_run.setdefault(rid, set()).update(found)
        for f in found:
            flags[f] = True
    return flags, by_run


def scan_procs(run_id=None):
    """Which stack parts are alive; run_id limits the answer to that run."""
    flags, by_run = _scan_procs()
    if run_id is None:
        return flags
    out = {k: False for k in flags}
    for f in by_run.get(run_id, ()):
        out[f] = True
    return out


def live_runs():
    """run_id -> set(parts) for every live W2.60 stack (env-stamped only)."""
    _, by_run = _scan_procs()
    return {rid: parts for rid, parts in by_run.items()
            if parts.intersection(STACK_PARTS)}


def pid_is_this_run(pid, run_id):
    """True only when pid is alive and its OWN environment names this run.

    Checking the process identity (not just `kill(pid, 0)`) is what makes a
    recycled PID harmless: the new process carries no run stamp (D1).
    """
    if not run_id:
        return False
    try:
        pid = int(pid)
    except Exception:
        return False
    return pid_alive(pid) and _proc_run_id(pid) == run_id


def read_yaml_meta(path):
    meta = {}
    try:
        text = Path(path).read_text(encoding='utf-8')
    except Exception:
        return meta
    for line in text.splitlines():
        if ':' not in line or line.strip().startswith('#'):
            continue
        k, v = line.split(':', 1)
        k, v = k.strip(), v.strip()
        if k == 'origin':
            meta['origin'] = [float(x) for x in v.strip('[]').split(',')]
        elif k in ('resolution',):
            meta['resolution'] = float(v)
        elif k in ('image',):
            meta['image'] = v.strip('"\'')
        elif k in ('negate',):
            meta['negate'] = int(float(v))
    return meta


def pgm_to_png(pgm_path, png_path):
    raw = Path(pgm_path).read_bytes()
    fields, idx = [], 0
    while len(fields) < 4:
        nl = raw.index(b'\n', idx)
        fields.extend(raw[idx:nl].split())
        idx = nl + 1
    w, h = int(fields[1]), int(fields[2])
    pix = raw[idx:idx + w * h]
    rows = []
    for r in range(h - 1, -1, -1):        # PGM rows top-down -> PNG top-down
        row = bytearray()
        base = r * w
        for c in range(w):
            v = pix[base + c]
            row += bytes((20, 20, 20)) if v < 90 else (
                bytes((248, 248, 248)) if v > 205 else bytes((150, 160, 175)))
        rows.append(row)

    def chunk(tag, data):
        c = tag + data
        return struct.pack('>I', len(data)) + c + struct.pack('>I', zlib.crc32(c) & 0xffffffff)

    body = b''.join(b'\x00' + bytes(r) for r in rows)
    png = (b'\x89PNG\r\n\x1a\n'
           + chunk(b'IHDR', struct.pack('>IIBBBBB', w, h, 8, 2, 0, 0, 0))
           + chunk(b'IDAT', zlib.compress(body, 6)) + chunk(b'IEND', b''))
    Path(png_path).write_bytes(png)


def find_map_png():
    env = os.environ.get('W260_MAP_PNG')
    if env and Path(env).exists():
        return Path(env)
    cands = sorted(RUNS.glob('w257slam_*/map_quality/map_plain.png'),
                   key=lambda p: p.stat().st_mtime, reverse=True)
    if cands:
        return cands[0]
    pgms = sorted((W257 / 'maps' / 'slam').glob('*.pgm'),
                  key=lambda p: p.stat().st_mtime, reverse=True)
    if pgms:
        out = STATE / 'map_auto.png'
        try:
            pgm_to_png(pgms[0], out)
            return out
        except Exception:
            return None
    return None


MAP_PNG = find_map_png()
MAP_META = read_yaml_meta(SLAM_YAML)


def png_size(path):
    try:
        b = Path(path).read_bytes()[:24]
        return struct.unpack('>II', b[16:24])
    except Exception:
        return (None, None)


_MAP_WH = png_size(MAP_PNG) if MAP_PNG else (None, None)


def map_meta():
    return {'width': _MAP_WH[0], 'height': _MAP_WH[1],
            'resolution': MAP_META.get('resolution'),
            'origin': MAP_META.get('origin', [])[:2],
            'offset': list(MAP_OFFSET),
            'frame': 'map = world + (%.1f, %.1f), y up; origin = lower-left cell corner'
                     % MAP_OFFSET,
            'png': '/api/map.png' if MAP_PNG else None}


# --------------------------------------------------------------------------- #
# console state / actions
# --------------------------------------------------------------------------- #
def load_active():
    return load_json(ACTIVE_FILE, {}) or {}


ACTIVE = load_active()


def persist_active():
    write_json(ACTIVE_FILE, ACTIVE)


def console_event(run_id, text):
    rec = {'t_wall': datetime.now().astimezone().isoformat(timespec='seconds'),
           'epoch': time.time(), 'run_id': run_id, 'text': text}
    try:
        with open(CONSOLE_LOG, 'a', encoding='utf-8') as fh:
            fh.write(json.dumps(rec, ensure_ascii=False) + '\n')
    except Exception:
        pass


def _sanitize_active():
    """Drop the parts of a persisted ACTIVE pointer that cannot be true (D1).

    A run dir that no longer exists is garbage; a launcher pid whose own
    environment does not name this run is dead or recycled and must not keep
    the console believing a past run is still active (three console restarts
    used to leave such a stale ACTIVE behind).
    """
    rid = ACTIVE.get('run_id')
    if not rid:
        return
    # Inline the path check: _sanitize_active() runs at import time, before
    # discover_run_dir() is defined below.
    if not valid_id(rid) or (not (RUNS / rid).is_dir() and archive_run(rid) is None):
        console_event(rid, '控制台启动：ACTIVE 指向不存在的运行目录，已清除')
        ACTIVE.clear()
        persist_active()
        return
    pid = ACTIVE.get('pid')
    if pid and not pid_is_this_run(pid, rid):
        ACTIVE['pid'] = None
        ACTIVE['stale_pid_cleared'] = True
        persist_active()
        console_event(rid, '控制台启动：ACTIVE 启动器 pid 已失效（含 PID 复用保护），已清除')


_sanitize_active()


def run_alive(run_id):
    """True when some process stamped with this run id is a live stack part."""
    if not run_id:
        return False
    return bool(live_runs().get(run_id))


def active_alive():
    rid = ACTIVE.get('run_id')
    if not rid:
        return False
    # pid identity first (PID-reuse safe), then any env-stamped stack process.
    return pid_is_this_run(ACTIVE.get('pid'), rid) or run_alive(rid)


def _run_mtime(run_id):
    try:
        return discover_run_dir(run_id).stat().st_mtime
    except (AttributeError, OSError):
        pass
    return 0.0


def default_run_id():
    """Newest run with any recorded result (the console's fallback view)."""
    cands = []
    for d in history_dirs():
        if ((d / 'vision' / 'records.jsonl').exists()
                or (d / 'patrol' / 'summary.json').exists()
                or (d / 'evaluation.json').exists()):
            try:
                cands.append((d.stat().st_mtime, d.name))
            except Exception:
                pass
    if not cands:
        return None
    cands.sort(reverse=True)
    return cands[0][1]


def current_run_id():
    """The one run every panel must show.

    Priority: the console's own live run, any live stack run (a launcher
    started outside the console), the newest run with results, and only then
    a historical ACTIVE pointer.  ACTIVE is never trusted once its processes
    are gone — that stale pointer made the task log show an older run than the
    run-results panel (W2.67-06 D1).
    """
    rid = ACTIVE.get('run_id')
    live = live_runs()
    if rid and (rid in live or pid_is_this_run(ACTIVE.get('pid'), rid)):
        return rid
    if live:
        return max(live, key=_run_mtime)
    newest = default_run_id()
    if newest:
        return newest
    if rid and discover_run_dir(rid):
        return rid
    return None


def history_dirs():
    archived = {entry.name: entry for entry in archive_runs()}
    yield from archived.values()
    for entry in RUNS.glob('w260_*'):
        if entry.name not in archived and discover_run_dir(entry.name) == entry:
            yield entry


def discover_run_dir(run_id):
    if not valid_id(run_id):
        return None
    if ACTIVE.get("run_id") == run_id and ACTIVE.get("resumed") and pid_is_this_run(ACTIVE.get("pid"), run_id):
        try:
            return resume_run(run_id, check_files=False)
        except (OSError, ValueError):
            pass
    archive = archive_run(run_id)
    if archive is not None:
        return archive
    path = RUNS / run_id
    return path if path.is_dir() and path.resolve() == RUNS.resolve() / run_id else None


def read_scenario(d):
    try:
        return (d / 'scenario.txt').read_text(encoding='utf-8').strip() or None
    except Exception:
        return None


def read_lines(path, max_bytes=None):
    try:
        p = Path(path)
        if max_bytes:
            size = p.stat().st_size
            with open(p, 'rb') as fh:
                if size > max_bytes:
                    fh.seek(size - max_bytes)
                data = fh.read()
            text = data.decode('utf-8', 'ignore')
            lines = text.splitlines()
            return lines[1:] if size > max_bytes else lines
        return p.read_text(encoding='utf-8', errors='ignore').splitlines()
    except Exception:
        return []


def load_jsonl(path, max_bytes=None):
    out = []
    for line in read_lines(path, max_bytes=max_bytes):
        line = line.strip()
        if not line:
            continue
        try:
            out.append(json.loads(line))
        except Exception:
            continue
    return out


def tail_jsonl(path):
    for line in reversed(read_lines(path, max_bytes=32768)):
        line = line.strip()
        if not line:
            continue
        try:
            return json.loads(line)
        except Exception:
            continue
    return None


def start_mission(body):
    scenario = str(body.get('scenario', 'SCN-A')).upper()
    if scenario not in SCENARIOS:
        return 400, {'ok': False, 'error': f'未知场景 {scenario}'}
    world = W257 / 'world' / ('w257_%s.sdf' % scenario.lower().replace('-', '_'))
    if not world.exists():
        return 400, {'ok': False, 'error': f'场景世界文件不存在：{world.name}'}
    with LOCK:
        procs = scan_procs()
        if (procs['gazebo'] or procs['launcher'] or procs['nav2']
                or procs['mapping'] or procs['patrol']):
            return 409, {'ok': False,
                         'error': '已有 Gazebo/Nav2/启动器进程在运行，禁止重复启动',
                         'procs': procs}
        if active_alive():
            return 409, {'ok': False, 'error': '当前控制台已有运行中的巡检'}
        run_id = body.get('run_id') or ('w260_%s_web%04x'
                                        % (time.strftime('%Y%m%d_%H%M%S'),
                                           int(time.time() * 997) & 0xffff))
        if (RUNS / run_id).exists() or archive_run(run_id):
            return 409, {'ok': False, 'error': f'运行目录已存在：{run_id}'}
        env = os.environ.copy()
        env['W260_SCENARIO'] = scenario
        env['W260_RUN_ID'] = run_id
        env['W260_VISION_PORT'] = str(VISION_PORT)
        log = open(STATE / f'launcher_{run_id}.log', 'wb')
        try:
            proc = subprocess.Popen(['bash', str(LAUNCHER)], cwd=str(W260), env=env,
                                    stdout=log, stderr=subprocess.STDOUT,
                                    start_new_session=True)
        except Exception as exc:
            log.close()
            return 500, {'ok': False, 'error': f'无法启动：{exc}'}
        ACTIVE.clear()
        ACTIVE.update({'run_id': run_id, 'pid': proc.pid, 'scenario': scenario,
                       'started_epoch': time.time(), 'stop_requested': False,
                       'returncode': None, 'ended_epoch': None})
        persist_active()
        console_event(run_id, f'控制台启动 {scenario} 自主巡检（启动器 pid {proc.pid}）')

        def _watch(p):
            rc = p.wait()
            with LOCK:
                if ACTIVE.get('run_id') == run_id:
                    ACTIVE['returncode'] = rc
                    ACTIVE['ended_epoch'] = time.time()
                    persist_active()
            console_event(run_id, f'启动器退出（rc={rc}）')
            try:
                log.close()
            except Exception:
                pass

        threading.Thread(target=_watch, args=(proc,), daemon=True).start()
    return 200, {'ok': True, 'run_id': run_id, 'scenario': scenario, 'pid': proc.pid}


def stop_mission():
    with LOCK:
        if not active_alive():
            return 409, {'ok': False, 'error': '当前没有运行中的巡检'}
        STOP_FLAG.write_text(str(time.time()))
        ACTIVE['stop_requested'] = True
        persist_active()
        run_id = ACTIVE.get('run_id')
        launcher_pid = ACTIVE.get('pid')
    console_event(run_id, '请求安全停止：触碰 /tmp/w260_stop（启动器分级收栈）')

    def _repeat():
        deadline = time.time() + 120
        while time.time() < deadline:
            # Stop repeating once the launcher this stop targeted is gone.  A
            # resume of the same run id starts a NEW launcher: without this
            # check the 120 s repeat window would kill it at startup
            # (real-run fix, W2.60-R1).
            if (not active_alive() or not pid_alive(launcher_pid)
                    or ACTIVE.get('pid') != launcher_pid):
                break
            try:
                STOP_FLAG.write_text(str(time.time()))
            except Exception:
                pass
            time.sleep(2.0)
    threading.Thread(target=_repeat, daemon=True).start()
    return 200, {'ok': True, 'run_id': run_id}


# ----------------------------------------------------- W2.60 manager panel --
MANAGER_PHASE_ZH = {
    'IDLE': '待机', 'RUNNING': '巡检中', 'PAUSED': '已暂停',
    'RETURNING_HOME': '返回 HOME', 'COMPLETED': '已完成',
    'INCOMPLETE': '未完成（有站点失败，已安全返回）',
    'ABORTED_SAFE_HOME': '熔断中止（已安全返回）',
    'STOPPED': '已停止（操作员）', 'FAILED': '失败（无法安全完成）',
}
MANAGER_STATION_ZH = {
    'PENDING': '待执行', 'NAVIGATING': '导航中', 'NAV_RETRY': '导航重试',
    'OBSERVING': '观察中', 'VISION_WAIT': '等待视觉', 'OBS_RETRY': '观察重试',
    'DONE': '已完成', 'SKIPPED_DONE': '已完成（续跑跳过）',
    'FAILED_NAV': '导航失败', 'OBS_DEGRADED': '观察降级',
    'CANCELED': '已取消', 'FAILED': '失败',
}
RECOVERY_ZH = {
    'NONE': '正常', 'NAV_RETRY': '导航重试中', 'OBS_RETRY': '观察重试中',
    'VISION_WAIT': '等待视觉恢复', 'VISION_RESTART': '视觉节点重启中',
    'SAFE_HOME': '安全返回 HOME',
}
FAULT_ZH = {'NAV': '导航', 'VISION': '视觉', 'OBSERVATION': '观察',
            'INTERNAL': '内部'}


def _reason_zh(reason):
    if not reason:
        return ''
    s = str(reason)
    table = {
        'NAV_TIMEOUT': '导航超时', 'NAV_REJECTED': 'Nav2 拒绝目标',
        'NAV_NO_RESULT': 'Nav2 无结果', 'VISION_STALE': '视觉数据陈旧',
        'OBS_EVIDENCE_INSUFFICIENT': '观察证据不足',
        'operator_stop': '操作员安全停止',
        'consecutive_nav_failures': '连续导航失败熔断',
        'consecutive_failures': '连续失败熔断',
        'home_failed': '返回 HOME 失败', 'mission_end': '巡检结束',
        'mission_partial': '部分观察位失败后返回',
        'stations_failed': '存在失败观察位',
    }
    if s.startswith('NAV_STATUS_'):
        return 'Nav2 状态 %s' % s.rsplit('_', 1)[-1]
    if s.startswith('circuit_breaker:'):
        return '熔断：%s' % _reason_zh(s.split(':', 1)[1])
    return table.get(s, s)


def manager_state_path(d):
    return d / 'manager' / 'mission_state.json' if d else None


def load_manager(run_id):
    """Read the manager's own checkpoint + journal tail for the run.

    This is a pure read: the console never writes into a run directory.  When
    the run has no manager block (a W2.57 run), returns None so the UI can say
    so instead of inventing values.
    """
    d = discover_run_dir(run_id)
    if not d:
        return None
    p = manager_state_path(d)
    if not p or not p.exists():
        return None
    st = load_json(p)
    if not st:
        return {'run_id': run_id, 'unreadable': True}
    stations = []
    for name in st.get('stations_order') or []:
        rec = (st.get('stations') or {}).get(name) or {}
        stations.append({
            'station': name,
            'index': rec.get('index'),
            'state': rec.get('state'),
            'state_zh': MANAGER_STATION_ZH.get(rec.get('state'), rec.get('state')),
            'nav_attempts': rec.get('nav_attempts'),
            'obs_attempts': rec.get('obs_attempts'),
            'nav_log': (rec.get('nav_attempt_log') or []),
            'obs_log': (rec.get('obs_attempt_log') or []),
            'last_fault': rec.get('last_fault'),
            'completed': name in (st.get('completed') or []),
        })
    journal = load_jsonl(d / 'manager' / 'manager_events.jsonl')
    recent = [e for e in journal if e.get('event') in
              ('STATION_BEGIN', 'STATION_DONE', 'NAV_ATTEMPT', 'OBS_ATTEMPT',
               'FAULT', 'PAUSE_ACK', 'RESUME_ACK', 'PHASE', 'CIRCUIT_BREAKER',
               'VISION_RESTART_REQUEST', 'HOME_ATTEMPT', 'MISSION_END',
               'CHECKPOINT_LOADED')][-40:]
    summary = load_json(d / 'patrol' / 'summary.json') or {}
    mgr_summary = summary.get('manager') or {}
    # A checkpoint without MISSION_END was cut off (process kill, power loss):
    # the console must say "interrupted", not pretend the last station is still
    # being observed.  On resume the engine resets such stations to PENDING.
    # A run that is still live (its launcher/stack is running) has no
    # MISSION_END yet either — that is normal progress, not an interruption
    # (real-run fix, W2.60-R1: live runs showed every station as "待重做（中断）").
    live = bool(ACTIVE.get('run_id') == run_id and active_alive())
    interrupted = (not any(e.get('event') == 'MISSION_END' for e in journal)
                   and not live)
    if interrupted:
        for row in stations:          # NB: not `st` — that holds the checkpoint
            if row['state'] in ('NAVIGATING', 'NAV_RETRY', 'OBSERVING',
                                'OBS_RETRY', 'VISION_WAIT'):
                row['state_before_interrupt'] = row['state']
                row['state'] = 'PENDING'
                row['state_zh'] = '待重做（中断）'
    try:
        copy_ready = bool(resume_run(run_id, check_files=False)) if not live else False
    except (OSError, ValueError):
        copy_ready = False
    return {
        'interrupted': interrupted,
        'run_id': run_id,
        'schema': st.get('schema'),
        'phase': st.get('phase'),
        'phase_zh': MANAGER_PHASE_ZH.get(st.get('phase'), st.get('phase')),
        'resumed': bool(st.get('resumed')),
        'stations': stations,
        'completed': st.get('completed') or [],
        'failed': st.get('failed') or [],
        'retries_total': st.get('retries_total'),
        'consecutive_failures': st.get('consecutive_failures'),
        'max_consecutive': st.get('max_consecutive'),
        'breaker_tripped': bool(st.get('breaker_tripped')),
        'vision_restart_requests': st.get('vision_restart_requests'),
        'recovery': dict(st.get('recovery') or {},
                         state_zh=RECOVERY_ZH.get((st.get('recovery') or {}).get('state'),
                                                  (st.get('recovery') or {}).get('state'))),
        'faults': [{**f, 'kind_zh': FAULT_ZH.get(f.get('kind'), f.get('kind')),
                    'reason_zh': _reason_zh(f.get('reason'))}
                   for f in (st.get('faults') or [])],
        'home_leg': st.get('home_leg'),
        'summary_reason': mgr_summary.get('reason'),
        'summary_reason_zh': _reason_zh(mgr_summary.get('reason')),
        'summary_state': summary.get('state'),
        'journal_recent': recent,
        'checkpoint_updated_at': st.get('updated_at'),
        'pause_flag': PAUSE_FLAG.exists(),
        'stop_flag': STOP_FLAG.exists(),
        'resumable': (copy_ready
                      and (st.get('phase') not in
                           ('COMPLETED', 'INCOMPLETE', 'ABORTED_SAFE_HOME',
                            'STOPPED', 'FAILED')
                           or st.get('phase') == 'STOPPED')
                      and bool([n for n in (st.get('stations_order') or [])
                                if n not in (st.get('completed') or [])])),
    }


def set_pause(paused):
    """Operator pause/resume: create or remove /tmp/w260_pause."""
    with LOCK:
        if not active_alive():
            return 409, {'ok': False, 'error': '当前没有运行中的巡检'}
        run_id = ACTIVE.get('run_id')
        if paused:
            PAUSE_FLAG.write_text(str(time.time()))
        else:
            try:
                PAUSE_FLAG.unlink()
            except FileNotFoundError:
                pass
        ACTIVE['paused'] = bool(paused)
        persist_active()
    console_event(run_id, '请求暂停巡检（/tmp/w260_pause）' if paused
                  else '请求恢复巡检（删除 /tmp/w260_pause）')
    return 200, {'ok': True, 'paused': bool(paused), 'run_id': run_id}


def resume_mission(body):
    """Relaunch the stack on an interrupted run; completed stations are skipped."""
    run_id = str(body.get('run_id') or '')
    if not run_id:
        return 400, {'ok': False, 'error': '缺少 run_id'}
    try:
        d = resume_run(run_id)
    except (OSError, ValueError) as error:
        return 409, {'ok': False, 'error': str(error)}
    mgr = load_json(d / "manager/mission_state.json")
    if not mgr:
        return 409, {'ok': False, 'error': '该运行没有任务管理器检查点，无法续跑'}
    with LOCK:
        procs = scan_procs()
        if (procs['gazebo'] or procs['launcher'] or procs['nav2']
                or procs['mapping'] or procs['patrol']):
            return 409, {'ok': False,
                         'error': '已有 Gazebo/Nav2/启动器进程在运行，禁止重复启动',
                         'procs': procs}
        if active_alive():
            return 409, {'ok': False, 'error': '当前控制台已有运行中的巡检'}
        scenario = read_scenario(d) or 'SCN-A'
        env = os.environ.copy()
        env['W260_SCENARIO'] = scenario
        env['W260_RESUME_RUN'] = run_id
        env['W260_VISION_PORT'] = str(VISION_PORT)
        log = open(STATE / f'launcher_{run_id}_resume.log', 'wb')
        try:
            proc = subprocess.Popen(['bash', str(LAUNCHER)], cwd=str(W260), env=env,
                                    stdout=log, stderr=subprocess.STDOUT,
                                    start_new_session=True)
        except Exception as exc:
            log.close()
            return 500, {'ok': False, 'error': f'无法启动：{exc}'}
        ACTIVE.clear()
        ACTIVE.update({'run_id': run_id, 'pid': proc.pid, 'scenario': scenario,
                       'started_epoch': time.time(), 'stop_requested': False,
                       'resumed': True, 'returncode': None, 'ended_epoch': None})
        persist_active()

        # Without a reaper the resumed launcher stays a zombie and blocks every
        # later start/resume; mirror what start_mission does (W2.60-R1).
        def _watch(p):
            rc = p.wait()
            with LOCK:
                if ACTIVE.get('pid') == p.pid:
                    ACTIVE['returncode'] = rc
                    ACTIVE['ended_epoch'] = time.time()
                    persist_active()
            console_event(run_id, f'续跑启动器退出（rc={rc}）')
            try:
                log.close()
            except Exception:
                pass

        threading.Thread(target=_watch, args=(proc,), daemon=True).start()
    console_event(run_id, '控制台请求续跑：已完成观察位将跳过，仅执行未完成站点')
    return 200, {'ok': True, 'run_id': run_id, 'pid': proc.pid, 'resumed': True}


def refresh_inventory(run_id, announce=True):
    d = discover_run_dir(run_id)
    if not d:
        return 409, {'ok': False, 'error': '没有可用的运行目录'}
    records = d / 'vision' / 'records.jsonl'
    if not records.exists():
        return 409, {'ok': False, 'error': '该运行没有视觉记录'}
    scenario = 'SCN-A'
    try:
        st = (d / 'scenario.txt').read_text(encoding='utf-8').strip()
        if st:
            scenario = st
    except Exception:
        pass
    out = STATE / f'inventory_{run_id}.json'
    cmd = [sys.executable, str(W257 / 'src' / 'w257_inventory.py'),
           '--records', str(records), '--out', str(out), '--scenario', scenario]
    try:
        r = subprocess.run(cmd, capture_output=True, text=True, timeout=180)
    except Exception as exc:
        return 500, {'ok': False, 'error': f'库存计算失败：{exc}'}
    if r.returncode != 0:
        return 500, {'ok': False, 'error': '库存计算失败',
                     'detail': (r.stderr or r.stdout)[-600:]}
    inv = load_json(out)
    if not inv:
        return 500, {'ok': False, 'error': '库存结果无法读取'}
    inv['_refresh'] = {'at': datetime.now().astimezone().isoformat(timespec='seconds'),
                       'records_mtime': records.stat().st_mtime,
                       'tool': 'w257_inventory.py'}
    write_json(out, inv)
    counts = inv.get('counts', {})
    if announce:
        console_event(run_id, '刷新库存：占用 %s / 空 %s / 未知 %s（%s 帧）'
                      % (counts.get('OCCUPIED'), counts.get('EMPTY'),
                         counts.get('UNKNOWN'), inv.get('frames_used')))
    return 200, {'ok': True, 'inventory': trim_inventory(inv, run_id, 'refresh')}


AUTO_INV = {'at': 0.0, 'busy': False}


def maybe_auto_refresh_inventory(run_id, alive, inv):
    """While a patrol is running, keep the panel fed from the real records.

    The launcher computes inventory.json only at the end of a run.  The A5 task
    asks for "timely" inventory updates, so during an active run the console
    recomputes from the run's own records.jsonl at most every 12 s, in a daemon
    thread (never blocks /api/state).  The final launcher result still wins once
    the run ends.
    """
    if not alive or not run_id:
        return
    d = discover_run_dir(run_id)
    if not d:
        return
    if inv and inv.get('source') == 'run':
        return                       # the run's own final inventory already exists
    records = d / 'vision' / 'records.jsonl'
    if not records.exists() or records.stat().st_size < 2000:
        return
    now = time.time()
    if AUTO_INV['busy'] or now - AUTO_INV['at'] < 12.0:
        return
    AUTO_INV['at'] = now
    AUTO_INV['busy'] = True

    def _job():
        try:
            refresh_inventory(run_id, announce=False)
        except Exception:
            pass
        finally:
            AUTO_INV['busy'] = False
    threading.Thread(target=_job, daemon=True).start()


def trim_inventory(inv, run_id, source):
    slots = []
    for s in inv.get('slots', []):
        e = s.get('evidence', {}) or {}
        slots.append({
            'slot_id': s.get('slot_id'), 'state': s.get('state'),
            'object_id': s.get('object_id'), 'sku_id': s.get('sku_id'),
            'unknown_reason': s.get('unknown_reason'),
            'last_seen_sim': s.get('last_seen_sim'),
            'last_decidable_sim': s.get('last_decidable_sim'),
            'frames_decidable': e.get('frames_decidable'),
            'visible_fraction': e.get('roi_visible_fraction'),
            'occluded_frames': e.get('occluded_frames'),
            'attribution': e.get('attribution'),
        })
    slots.sort(key=lambda s: (s.get('slot_id') or ''))
    return {'run_id': run_id, 'source': source, 'scenario': inv.get('scenario'),
            'counts': inv.get('counts'), 'slots': slots,
            'anomalies': inv.get('anomalies', []),
            'anomaly_counts': inv.get('anomaly_counts', {}),
            'frames_used': inv.get('frames_used'),
            'first_sim_stamp': inv.get('first_sim_stamp'),
            'last_sim_stamp': inv.get('last_sim_stamp'),
            'generated_at': inv.get('generated_at'),
            '_refresh': inv.get('_refresh')}


def inventory_for(run_id):
    """Newest real inventory for the run: console refresh file or the run's own."""
    d = discover_run_dir(run_id)
    cands = []
    if d:
        p = d / 'inventory.json'
        if p.exists():
            cands.append(p)
    p = STATE / f'inventory_{run_id}.json'
    if p.exists():
        cands.append(p)
    if not cands and active_alive():
        # A run is in progress and has not produced its inventory yet: show
        # "waiting", never the previous run's stock as if it were current.
        return None
    if not cands:
        # fall back to the newest completed run that has an inventory
        for rid in recent_run_ids(8):
            d = discover_run_dir(rid)
            if d is None:
                continue
            p = d / 'inventory.json'
            if p.exists():
                return trim_inventory(load_json(p) or {}, rid, 'last_run')
        return None
    p = max(cands, key=lambda q: q.stat().st_mtime)
    inv = load_json(p) or {}
    source = 'refresh' if p.parent == STATE else 'run'
    return trim_inventory(inv, run_id, source)


def recent_run_ids(limit=10):
    ids = []
    for d in history_dirs():
        # Same admission rule as default_run_id(): the task log and the
        # run-results panel must never disagree about which runs exist (D1).
        if ((d / 'patrol' / 'summary.json').exists()
                or (d / 'evaluation.json').exists()
                or (d / 'vision' / 'records.jsonl').exists()):
            try:
                ids.append((d.stat().st_mtime, d.name))
            except Exception:
                pass
    ids.sort(reverse=True)
    return [n for _, n in ids[:limit]]


def run_phase(run_id, alive):
    d = discover_run_dir(run_id)
    if not d:
        return 'STARTING' if alive else 'IDLE'
    log = '\n'.join(read_lines(d / 'logs' / 'run.log'))
    if 'DONE out=' in log:
        if alive:
            return 'FINISHING'
        return _final_phase(d)
    if 'patrol DONE' in log:
        return 'HOLDING' if alive else _final_phase(d)
    if 'STACK READY' in log:
        return 'PATROL' if alive else 'STOPPED'
    if 'gate_rc=' in log:
        return 'GATE' if alive else 'STOPPED'
    return 'STARTING' if alive else 'STOPPED'


def _final_phase(d):
    ps = load_json(d / 'patrol' / 'summary.json') or {}
    st = ps.get('state')
    if st == 'COMPLETED':
        return 'COMPLETED'
    if st == 'STOPPED':
        return 'STOPPED'
    return 'FAILED'


def _run_succeeded(d):
    ps = load_json(d / 'patrol' / 'summary.json') or {}
    return ps.get('state') == 'COMPLETED'


def nav_mission(events, route):
    nav = {'state': 'IDLE', 'goal_name': None, 'goal': None, 'last_result': None}
    mission = {'state': 'IDLE', 'current': '等待启动', 'obs_done': 0,
               'obs_total': len(route.get('stations', [])) if route else 2}
    for e in events:
        name = e.get('event')
        if name == 'depart':
            nav.update({'state': 'NAVIGATING', 'goal_name': e.get('station'),
                        'goal': e.get('goal')})
            mission['current'] = '前往 %s' % e.get('station')
        elif name == 'nav result':
            nav['last_result'] = {'name': e.get('name'), 'status': e.get('status'),
                                  'dur_sim_s': e.get('dur_sim_s')}
            if e.get('status') == 4:
                nav['state'] = 'IDLE'
                if str(e.get('name', '')).startswith('obs_'):
                    mission['obs_done'] = min(mission['obs_done'] + 1, mission['obs_total'])
                mission['current'] = '到达 %s' % e.get('name')
            elif e.get('status') in (5, -4):
                nav['state'] = 'CANCELED'
                mission['current'] = '%s 导航取消' % e.get('name')
            else:
                nav['state'] = 'FAILED'
                mission['current'] = '导航失败 %s' % e.get('name')
        elif name == 'observation window':
            mission['current'] = '观察 %s' % e.get('station')
        elif name == 'mission complete':
            mission['state'] = 'COMPLETED'
            mission['current'] = '任务完成'
        elif name == 'perception flowing':
            pass
    return nav, mission


def build_state():
    procs = scan_procs()
    run_id = current_run_id()
    # 'alive' belongs to the run being shown, not to a stale ACTIVE pointer.
    alive = run_alive(run_id) or pid_is_this_run(ACTIVE.get('pid'), run_id)
    act_match = ACTIVE.get('run_id') == run_id
    d = discover_run_dir(run_id)
    route = load_json(ROUTES, {}) or {}
    phase = run_phase(run_id, alive)
    stopped_here = (act_match and bool(ACTIVE.get('stop_requested')))
    if stopped_here:
        phase = 'STOPPING' if alive else 'STOPPED'
    events = load_jsonl(d / 'patrol' / 'events.jsonl') if d else []
    nav, mission = nav_mission(events, route)
    if stopped_here and not alive:
        mission['current'] = '已安全停止（操作员请求）'
    patrol_summary = load_json(d / 'patrol' / 'summary.json') if d else None
    if patrol_summary:
        mission['state'] = patrol_summary.get('state') or mission['state']
        mission['duration_sim_s'] = patrol_summary.get('duration_sim_s')
        mission['stations'] = [{'station': s.get('station'),
                                'status': (s.get('nav') or {}).get('status'),
                                'dur_sim_s': (s.get('nav') or {}).get('dur_sim_s'),
                                'recoveries': (s.get('nav') or {}).get('recoveries')}
                               for s in patrol_summary.get('stations', [])]
        hl = patrol_summary.get('home_leg') or {}
        mission['home_leg'] = {'status': (hl.get('nav') or {}).get('status'),
                               'dur_sim_s': (hl.get('nav') or {}).get('dur_sim_s')}
    elif phase in ('PATROL', 'GATE', 'STARTING', 'HOLDING') and mission['current'] == '等待启动':
        mission['current'] = '系统启动中'

    # robot pose + walked trail (map frame; recorded from TF by the launcher)
    robot_map = None
    trail = []
    if d:
        ap = d / 'amcl_path.jsonl'
        last = tail_jsonl(ap)
        if last and isinstance(last.get('map'), dict):
            robot_map = last['map']
        pts = load_jsonl(ap, max_bytes=400000)
        if pts:
            step = max(1, len(pts) // 400)
            for r in pts[::step]:
                m = r.get('map') or {}
                if 'x' in m and 'y' in m:
                    trail.append([round(m['x'], 3), round(m['y'], 3)])
    robot_world = None
    if robot_map:
        robot_world = {'x': round(robot_map['x'] - MAP_OFFSET[0], 3),
                       'y': round(robot_map['y'] - MAP_OFFSET[1], 3),
                       'yaw': robot_map.get('yaw')}

    vision = None
    try:
        with urllib.request.urlopen(
                'http://127.0.0.1:%d/status.json' % VISION_PORT, timeout=0.5) as r:
            st = json.loads(r.read())
        last = st.get('last') or {}
        vision = {'connected': True,
                  'frames': st.get('frames') or st.get('stats', {}),
                  'sim_stamp': last.get('sim_stamp'),
                  'counts': last.get('counts'),
                  'markers': len(last.get('markers') or []),
                  'detections': len(last.get('detections') or []),
                  'decidable': len(last.get('decidable_slots') or {})}
    except Exception:
        vision = {'connected': procs['vision'], 'frames': None}

    manager = load_manager(run_id)
    inv = inventory_for(run_id)
    maybe_auto_refresh_inventory(run_id, alive, inv)
    if inv and inv.get('source') == 'last_run':
        # Never show the previous run's stock while a (new) run is active.
        inv = None
    last_run = None
    ids = recent_run_ids(8)
    if ids:
        last_run = run_summary(ids[0])
    return {
        'now': time.time(),
        'console': {'port': PORT, 'started_epoch': CONSOLE_STARTED,
                    'mode': 'LIVE-SUPERVISOR'},
        'map': map_meta(),
        'run': {'id': run_id,
                'scenario': (ACTIVE.get('scenario') if act_match else None)
                            or read_scenario(d),
                'active': alive,
                'pid': ACTIVE.get('pid') if act_match else None,
                'started_epoch': ACTIVE.get('started_epoch') if act_match else None,
                'stop_requested': bool(ACTIVE.get('stop_requested')) if act_match else False,
                'returncode': ACTIVE.get('returncode') if act_match else None,
                'phase': phase, 'dir': str(d) if d else None,
                'patrol_state': (patrol_summary or {}).get('state'),
                'error': (patrol_summary or {}).get('error')},
        'process': procs,
        'vision': vision,
        'robot': {'map': robot_map, 'world': robot_world},
        'trail': trail,
        'nav': nav,
        'mission': mission,
        'manager': manager,
        'inventory': inv,
        'last_run': last_run,
        'camera': {'stream': '/api/camera.mjpg', 'connected': bool(vision and vision.get('connected'))},
    }


def run_summary(run_id):
    d = discover_run_dir(run_id)
    if d is None:
        return {"id": run_id, "state": None}
    ps = load_json(d / 'patrol' / 'summary.json') or {}
    ev = load_json(d / 'evaluation.json') or {}
    inv = load_json(d / 'inventory.json') or {}
    ae = load_json(d / 'amcl_eval.json') or {}
    es = ev.get('summary') or {}
    return {'id': run_id, 'state': ps.get('state'), 'error': ps.get('error'),
            'scenario': (d / 'scenario.txt').read_text().strip()
            if (d / 'scenario.txt').exists() else ev.get('scenario'),
            'duration_sim_s': ps.get('duration_sim_s'),
            'stations': [{'station': s.get('station'),
                          'status': (s.get('nav') or {}).get('status'),
                          'dur_sim_s': (s.get('nav') or {}).get('dur_sim_s'),
                          'recoveries': (s.get('nav') or {}).get('recoveries')}
                         for s in ps.get('stations', [])],
            'home_leg': {'status': ((ps.get('home_leg') or {}).get('nav') or {}).get('status'),
                         'dur_sim_s': ((ps.get('home_leg') or {}).get('nav') or {}).get('dur_sim_s')},
            'eval': {'expected_correct': es.get('expected_correct'),
                     'states_correct_vs_gt': es.get('states_correct_vs_gt'),
                     'identity_correct': es.get('identity_correct'),
                     'false_empty_critical': es.get('false_empty_critical'),
                     'anomalies_as_expected': es.get('anomalies_as_expected')},
            'counts': inv.get('counts'), 'anomalies': inv.get('anomalies', []),
            'amcl': {'mean_xy_m': ((ae.get('summary') or {}).get('xy_m') or {}).get('mean'),
                     'p95_xy_m': ((ae.get('summary') or {}).get('xy_m') or {}).get('p95'),
                     'max_xy_m': ((ae.get('summary') or {}).get('xy_m') or {}).get('max')},
            'ended_at': ps.get('ended_at')}


def list_runs(limit=10):
    out = []
    for rid in recent_run_ids(limit):
        out.append(run_summary(rid))
    return {'runs': out}


def run_detail(run_id):
    d = discover_run_dir(run_id)
    if not d:
        return 404, {'ok': False, 'error': '没有该运行目录'}
    return 200, {'ok': True, 'summary': run_summary(run_id),
                 'patrol': load_json(d / 'patrol' / 'summary.json'),
                 'inventory': trim_inventory(load_json(d / 'inventory.json') or {},
                                             run_id, 'run'),
                 'evaluation': load_json(d / 'evaluation.json'),
                 'amcl': load_json(d / 'amcl_eval.json'),
                 'dir': str(d)}


# --------------------------------------------------------------------------- #
# task log
# --------------------------------------------------------------------------- #
LAUNCHER_TEXT = (
    ('xacro + sim + spawn', 'Gazebo 启动，机器人在 HOME 生成'),
    ('GT recorder', '独立 GT 记录开始（Gazebo 真值，不进入识别链路）'),
    ('bridge + RSP + image bridge', 'ROS 桥接 / 机器人状态 / 相机桥接启动'),
    ('nav2 bringup', 'Nav2 + AMCL 启动（SLAM 地图）'),
    ('readiness gate', '就绪闸门检查开始'),
    ('AMCL path recorder', '定位轨迹记录启动（10 Hz TF）'),
    ('W2.57 perception node', '视觉感知节点启动'),
    ('patrol node', '巡检任务节点启动'),
    ('STACK READY', '系统就绪，自主巡检开始'),
    ('patrol DONE', '巡检动作完成，准备收尾'),
    ('stopping nodes gracefully', '停止节点（分级清理）'),
    ('GT parse', '解析 Gazebo 真值'),
    ('inventory + scoring', '库存判定 / GT 对照 / 定位评估'),
    ('DONE out=', '本次运行结束'),
    ('teardown (graded)', '分级收栈完成检查'),
)


def _launcher_entries(d):
    out = []
    if not d:
        return out
    date_iso = None
    launch = read_lines(d / 'logs' / 'launch_record.log')
    for line in launch:
        m = re.search(r'at=(\S+)', line)
        if m:
            date_iso = m.group(1)
            break
    base_date = None
    if date_iso:
        try:
            base_date = datetime.fromisoformat(date_iso).date()
        except Exception:
            base_date = None
    if base_date is None:
        try:
            base_date = datetime.fromtimestamp(d.stat().st_mtime).date()
        except Exception:
            return out
    for line in read_lines(d / 'logs' / 'run.log'):
        m = re.match(r'^\[(\d\d):(\d\d):(\d\d)\]\s*(.+)$', line.strip())
        if not m:
            continue
        text = m.group(4)
        zh = None
        for key, val in LAUNCHER_TEXT:
            if text.startswith(key):
                zh = val
                if key == 'readiness gate':
                    continue
                break
        if not zh:
            continue
        try:
            dt = datetime.combine(base_date,
                                  datetime.strptime('%s:%s:%s' % m.group(1, 2, 3),
                                                    '%H:%M:%S').time()).astimezone()
            epoch = dt.timestamp()
        except Exception:
            epoch = None
        out.append({'epoch': epoch, 'kind': 'system', 'text': zh})
    return out


def _patrol_entries(events):
    out = []
    for e in events:
        name = e.get('event')
        text = None
        kind = 'mission'
        if name == 'waiting for navigate_to_pose':
            text = '等待 Nav2 导航服务'
        elif name == 'action server ready':
            text = 'Nav2 导航服务就绪'
        elif name == 'TF OK':
            text = '定位就绪（map→base_footprint）'
        elif name == 'perception flowing':
            text = '视觉感知开始输出（%s 帧）' % e.get('frames')
        elif name == 'depart':
            g = e.get('goal') or [None, None]
            text = '出发前往 %s（目标 map %.2f, %.2f）' % (
                e.get('station'), g[0] if g[0] is not None else float('nan'),
                g[1] if g[1] is not None else float('nan'))
        elif name == 'nav result':
            ok = e.get('status') == 4
            text = '%s %s：Nav2 状态 %s，用时 %.1f s' % (
                '到达' if ok else '导航失败', e.get('name'), e.get('status'),
                float(e.get('dur_sim_s') or 0.0))
            kind = 'mission-ok' if ok else 'mission-bad'
        elif name == 'observation window':
            dur = e.get('dur_sim_s')
            if dur is None and e.get('t0') is not None and e.get('t1') is not None:
                dur = float(e['t1']) - float(e['t0'])
            text = '开始观察 %s（窗口 %.1f s，%s 帧）' % (
                e.get('station'), float(dur or 0.0), e.get('frames'))
        elif name == 'mission complete':
            text = 'HOME 到达，任务完成'
            kind = 'mission-ok'
        if not text:
            continue
        epoch = None
        try:
            epoch = datetime.fromisoformat(e.get('t_wall')).timestamp()
        except Exception:
            pass
        out.append({'epoch': epoch, 'kind': kind, 'text': text})
    return out


def _console_entries(run_id):
    out = []
    for r in load_jsonl(CONSOLE_LOG):
        if run_id and r.get('run_id') not in (run_id, None):
            continue
        out.append({'epoch': r.get('epoch'), 'kind': 'console',
                    'text': r.get('text')})
    return out


def _manager_entries(d):
    """Mission-manager decisions in the task log: retries, faults, pause."""
    out = []
    if not d:
        return out
    for e in load_jsonl(d / 'manager' / 'manager_events.jsonl'):
        name = e.get('event')
        text = None
        kind = 'mission'
        if name == 'STATION_BEGIN':
            text = '开始观察位 %s（第 %d 个）' % (e.get('station'), (e.get('index') or 0) + 1)
        elif name == 'STATION_DONE':
            text = '观察位 %s 完成（导航 %s 次 / 观察 %s 次）' % (
                e.get('station'), e.get('nav_attempts'), e.get('obs_attempts'))
            kind = 'mission-ok'
        elif name == 'STATION_SKIPPED_COMPLETED':
            text = '续跑：跳过已完成观察位 %s' % e.get('station')
        elif name == 'NAV_ATTEMPT':
            if (e.get('attempt') or 1) > 1:
                text = '%s 导航重试第 %d 次（%s）' % (
                    e.get('station'), e.get('attempt'),
                    {'VIA_HOME': '经 HOME 重新规划', 'REPLAN': '重新规划'}.get(
                        e.get('strategy'), e.get('strategy')))
                kind = 'mission-bad'
        elif name == 'OBS_ATTEMPT':
            if (e.get('attempt') or 1) > 1:
                text = '%s 观察重试第 %d 次' % (e.get('station'), e.get('attempt'))
                kind = 'mission-bad'
        elif name == 'FAULT':
            text = '故障[%s] %s：%s（第 %s 次）' % (
                FAULT_ZH.get(e.get('kind'), e.get('kind')), e.get('station'),
                _reason_zh(e.get('reason')), e.get('attempt'))
            kind = 'mission-bad'
        elif name == 'PAUSE_ACK':
            text = '巡检已暂停（%s）' % (e.get('station') or '—')
        elif name == 'RESUME_ACK':
            text = '巡检恢复（%s）' % (e.get('station') or '—')
        elif name == 'VISION_RESTART_REQUEST':
            text = '视觉节点无新帧，已请求重启视觉节点（%s）' % (e.get('station') or '—')
            kind = 'mission-bad'
        elif name == 'CIRCUIT_BREAKER':
            text = '连续失败熔断（%s），停止巡检并尝试安全返回 HOME' % _reason_zh(e.get('reason'))
            kind = 'mission-bad'
        elif name == 'HOME_ATTEMPT':
            text = '返回 HOME 第 %d 次尝试（%s）' % (
                e.get('attempt') or 0, _reason_zh(str(e.get('reason', '')).split(':')[0]))
        elif name == 'MISSION_END':
            text = '任务结束：%s' % MANAGER_PHASE_ZH.get(e.get('state'), e.get('state'))
            kind = 'mission-ok' if e.get('state') == 'COMPLETED' else 'mission-bad'
        elif name == 'CHECKPOINT_LOADED':
            text = '续跑：加载检查点（已完成 %s 个观察位，历史重试 %s 次）' % (
                e.get('completed'), e.get('retries_total'))
            kind = 'mission-ok' if (e.get('completed') or 0) else 'mission'
        if not text:
            continue
        out.append({'epoch': None, 'kind': kind, 'text': text, 't_sim': e.get('t_sim')})
    return out


def build_log(run_id, since):
    d = discover_run_dir(run_id)
    entries = (_console_entries(run_id)
               + _launcher_entries(d)
               + _patrol_entries(load_jsonl(d / 'patrol' / 'events.jsonl') if d else [])
               + _manager_entries(d))
    # stable sort: epoch when known, file order otherwise
    for i, e in enumerate(entries):
        e['_i'] = i
    entries.sort(key=lambda e: (e['epoch'] if e['epoch'] is not None else 1e18, e['_i']))
    items = []
    for i, e in enumerate(entries):
        if i < since:
            continue
        t = ''
        if e['epoch']:
            try:
                t = datetime.fromtimestamp(e['epoch']).strftime('%H:%M:%S')
            except Exception:
                t = ''
        items.append({'i': i, 't': t, 'kind': e['kind'], 'text': e['text']})
    return {'items': items, 'next': len(entries), 'run_id': run_id}


# --------------------------------------------------------------------------- #
# HTTP
# --------------------------------------------------------------------------- #
class Handler(BaseHTTPRequestHandler):
    server_version = 'w260-console'

    def log_message(self, *args):
        return

    def _send(self, code, ctype, body):
        self.send_response(code)
        self.send_header('Content-Type', ctype)
        self.send_header('Cache-Control', 'no-store')
        self.send_header('Content-Length', str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def _json(self, code, obj):
        self._send(code, 'application/json; charset=utf-8',
                   json.dumps(obj, ensure_ascii=False).encode('utf-8'))

    def _static(self, name, ctype):
        p = STATIC / name
        if not p.exists():
            return self._json(404, {'ok': False, 'error': 'missing static ' + name})
        self._send(200, ctype, p.read_bytes())

    def do_GET(self):
        u = urlparse(self.path)
        p = u.path
        q = parse_qs(u.query)
        try:
            if p in ('/', '/index.html'):
                return self._static('index.html', 'text/html; charset=utf-8')
            if p == '/style.css':
                return self._static('style.css', 'text/css; charset=utf-8')
            if p == '/app.js':
                return self._static('app.js', 'application/javascript; charset=utf-8')
            if p == '/favicon.ico':
                return self._send(204, 'image/x-icon', b'')
            if p == '/api/health':
                return self._json(200, {'ok': True, 'port': PORT,
                                        'started_epoch': CONSOLE_STARTED})
            if p == '/api/state':
                return self._json(200, build_state())
            if p == '/api/log':
                run_id = (q.get('run') or [current_run_id()])[0]
                since = int((q.get('since') or ['0'])[0])
                return self._json(200, build_log(run_id, since))
            if p == '/api/route':
                return self._json(200, load_json(ROUTES, {}) or {})
            if p == '/api/map.png':
                if MAP_PNG and Path(MAP_PNG).exists():
                    return self._send(200, 'image/png', Path(MAP_PNG).read_bytes())
                return self._send(404, 'text/plain; charset=utf-8',
                                  b'no SLAM map PNG (run W2.57 mapping first)')
            if p == '/api/camera.mjpg':
                return self._proxy_stream()
            if p == '/api/camera/latest.jpg':
                return self._proxy_latest()
            if p == '/api/runs':
                return self._json(200, list_runs())
            if p == '/api/run':
                run_id = (q.get('id') or [''])[0]
                code, obj = run_detail(run_id)
                return self._json(code, obj)
            if p == '/api/run/artifact':
                root = archive_run((q.get('id') or [''])[0])
                relative = Path((q.get('file') or [''])[0])
                if root is not None and not relative.is_absolute() and '..' not in relative.parts:
                    asset = (root / relative).resolve()
                    mime = {'.jpg': 'image/jpeg', '.jpeg': 'image/jpeg', '.png': 'image/png',
                            '.json': 'application/json', '.md': 'text/plain; charset=utf-8',
                            '.html': 'text/plain; charset=utf-8'}.get(asset.suffix.lower())
                    if (mime and asset.is_relative_to(root.resolve()) and asset.is_file()
                            and asset.stat().st_size <= 16 * 1024 * 1024):
                        return self._send(200, mime, asset.read_bytes())
                return self._json(404, {'ok': False, 'error': '找不到归档文件'})
            if p == '/api/manager':
                run_id = (q.get('run') or [current_run_id()])[0]
                mgr = load_manager(run_id)
                if mgr is None:
                    return self._json(404, {'ok': False,
                                            'error': '该运行没有任务管理器数据',
                                            'run_id': run_id})
                return self._json(200, {'ok': True, 'manager': mgr})
            return self._json(404, {'ok': False, 'error': 'not found'})
        except (BrokenPipeError, ConnectionResetError):
            return
        except Exception as exc:
            try:
                return self._json(500, {'ok': False, 'error': repr(exc)})
            except Exception:
                return

    def do_POST(self):
        p = urlparse(self.path).path
        try:
            n = int(self.headers.get('Content-Length') or 0)
            raw = self.rfile.read(n) if n else b'{}'
            body = json.loads(raw.decode('utf-8') or '{}')
        except Exception:
            body = {}
        try:
            if p == '/api/mission/start':
                code, obj = start_mission(body)
                return self._json(code, obj)
            if p == '/api/mission/stop':
                code, obj = stop_mission()
                return self._json(code, obj)
            if p == '/api/inventory/refresh':
                run_id = body.get('run') or (ACTIVE.get('run_id') if active_alive() else None) \
                    or current_run_id()
                code, obj = refresh_inventory(run_id)
                return self._json(code, obj)
            if p == '/api/mission/pause':
                code, obj = set_pause(bool(body.get('paused', True)))
                return self._json(code, obj)
            if p == '/api/mission/resume':
                code, obj = resume_mission(body)
                return self._json(code, obj)
            return self._json(404, {'ok': False, 'error': 'not found'})
        except Exception as exc:
            return self._json(500, {'ok': False, 'error': repr(exc)})

    # -- camera proxies (real vision node frames) ---------------------------
    def _proxy_latest(self):
        try:
            with urllib.request.urlopen(
                    'http://127.0.0.1:%d/latest.jpg' % VISION_PORT, timeout=1.0) as r:
                data = r.read()
            return self._send(200, 'image/jpeg', data)
        except Exception:
            return self._send(503, 'text/plain; charset=utf-8', b'vision not connected')

    def _proxy_stream(self):
        try:
            r = urllib.request.urlopen(
                'http://127.0.0.1:%d/stream.mjpg' % VISION_PORT, timeout=3.0)
        except Exception:
            return self._send(503, 'text/plain; charset=utf-8', b'vision not connected')
        ctype = r.headers.get('Content-Type', 'multipart/x-mixed-replace; boundary=frame')
        self.send_response(200)
        self.send_header('Content-Type', ctype)
        self.send_header('Cache-Control', 'no-store')
        self.end_headers()
        try:
            while True:
                chunk = r.read(8192)
                if not chunk:
                    break
                self.wfile.write(chunk)
                self.wfile.flush()
        except (BrokenPipeError, ConnectionResetError, OSError):
            pass
        finally:
            try:
                r.close()
            except Exception:
                pass


def main():
    global PORT
    ap = argparse.ArgumentParser()
    ap.add_argument('--port', type=int, default=PORT)
    ap.add_argument('--bind', default='0.0.0.0')
    a = ap.parse_args()
    PORT = a.port
    srv = ThreadingHTTPServer((a.bind, a.port), Handler)
    srv.daemon_threads = True
    print(json.dumps({'ok': True, 'console': 'w260', 'bind': a.bind,
                      'port': a.port, 'map_png': str(MAP_PNG) if MAP_PNG else None,
                      'launcher': str(LAUNCHER)}, ensure_ascii=False), flush=True)
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()

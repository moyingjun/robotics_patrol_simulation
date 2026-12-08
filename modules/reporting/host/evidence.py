"""Lightweight, traceable evidence for one run.

The run's existing records stay the source of truth: manager journal, task
reports, legs, inventory, vision records and the existing STOP proof. This
module copies no streams and writes new files only under an explicit output
directory, so an archived run is never modified.

Verdict policy (W2.67-25-R2, CTO review):
- COMPLETE requires every required leg (stations + HOME) to succeed, the
  manager to end COMPLETED with a MISSION_END event, identity-matched
  inventory/observation, a settled STOP proof and a clean close-out record.
- Explicit navigation, STOP or close-out failures make the run FAILED.
- Missing required end-of-mission, standstill or close-out evidence makes it
  INCOMPLETE_RECORDS: never COMPLETE.
- A manager-declared partial mission (INCOMPLETE / ABORTED_SAFE_HOME /
  STOPPED) with safe HOME is PARTIAL, never COMPLETE.
- File existence alone is never success; every record is checked for the same
  run_id and task_id before it is used.
"""
import argparse
from collections import Counter
from datetime import datetime, timezone
from hashlib import sha256
import json
import math
import os
from pathlib import Path
import re
import sys
from time import time

from support import TASK_ID, number, read, task_path

SCHEMA = 'w26725.evidence.1'
HASH_LIMIT = 2 * 1024 * 1024

# Thresholds copied from the existing STOP proof (modules/w2_67_08R3 ...):
# w266_stop_control.py QUIET_SECONDS = 2.0, GT_RADIUS = 0.01 m.
STANDSTILL_WINDOW_S = 2.0
STANDSTILL_DISPLACEMENT_M = 0.01
STANDSTILL_MIN_SAMPLES = 10

TERMINAL_PARTIAL = ('INCOMPLETE', 'ABORTED_SAFE_HOME', 'STOPPED')


def _files(path, pattern):
    return sorted(path.glob(pattern)) if path.is_dir() else []


def _jsonl_summary(path, cap=500_000):
    rows = 0
    try:
        with path.open('rb') as stream:
            for line in stream:
                if line.strip():
                    rows += 1
                    if rows >= cap:
                        break
    except OSError:
        return {'exists': False, 'rows': None}
    return {'exists': True, 'rows': rows}


def _sha(path):
    try:
        if path.stat().st_size > HASH_LIMIT:
            return None
        digest = sha256()
        with path.open('rb') as stream:
            for block in iter(lambda: stream.read(1 << 20), b''):
                digest.update(block)
        return digest.hexdigest()
    except OSError:
        return None


def _rel(run, path):
    try:
        return path.resolve().relative_to(run.resolve()).as_posix()
    except (OSError, ValueError):
        return path.as_posix()


def _manager_journal(path, limit=2 * 1024 * 1024):
    """All complete journal rows up to a bound; never replays large streams."""
    rows = []
    try:
        with path.open('rb') as stream:
            raw = stream.read(limit)
        for line in raw.split(b'\n'):
            if line.strip():
                try:
                    row = json.loads(line)
                except ValueError:
                    continue
                if isinstance(row, dict):
                    rows.append(row)
    except OSError:
        pass
    return rows


def _runtime_events(rows):
    for row in rows:
        event = row.get('event')
        if event not in ('NAV_RECOVERY', 'STATION_SKIPPED', 'HOME_RESULT'):
            continue
        detail = row.get('detail')
        fields = {**(detail if isinstance(detail, dict) else {}), **row}
        result = fields.get('result', fields.get('status', fields.get('outcome')))
        ok = fields.get('ok', fields.get('success', fields.get('arrived')))
        if type(ok) is not bool:
            code = str(result).upper()
            ok = (True if code in {'SUCCEEDED', 'ARRIVED', 'SUCCESS', 'OK', 'REACHED', 'HOME_REACHED'}
                  else False if code in {'FAILED', 'ABORTED', 'UNREACHABLE', 'HOME_UNREACHED'} else None)
        if fields.get('interrupted') is True and ok is False:
            ok = None
        yield {'event': event, 'station': fields.get('station') or fields.get('target') or fields.get('to'),
               'ok': ok, 'reason': fields.get('reason') or fields.get('error'),
               'attempt': fields.get('attempt', fields.get('attempts')), 'result': result,
               'strategy': fields.get('strategy')}


def _task(run, task_id):
    root = task_path(run, task_id)
    report = read(root / 'report.json')
    inventory = read(root / 'inventory.json')
    summary = read(root / 'engine_summary.json')
    legs = []
    for path in _files(root / 'patrol', 'leg_*.json'):
        row = read(path)
        action = row.get('action') or {}
        match = re.match(r'leg_(\d+)_', path.name)
        legs.append({'file': path.name, 'leg_number': int(match.group(1)) if match else 0,
                     'to': row.get('to'), 'ok': row.get('ok'),
                     'error': row.get('error'),
                     'already_at_station': bool(row.get('already_at_station')),
                     'action_terminal_status': action.get('terminal_status'),
                     'action_accepted': action.get('accepted'),
                     'via_home': bool(row.get('via_home'))})
    journal = _manager_journal(root / 'manager/manager_events.jsonl')
    journal = [row for row in journal
               if row.get('run_id', run.name) == run.name and row.get('task_id', task_id) == task_id]
    last = journal[-4:]
    report_identity = report.get('run_id') == run.name and report.get('task_id') == task_id
    inventory_identity = inventory.get('run_id') == run.name and inventory.get('task_id') == task_id
    summary_identity = summary.get('run_id') == run.name and summary.get('task_id') == task_id
    return {'task_id': task_id, 'report': report if report_identity else {},
            'report_identity': report_identity,
            'inventory': inventory if inventory_identity else {},
            'inventory_identity': inventory_identity,
            'engine_summary': summary if summary_identity else {},
            'engine_summary_identity': summary_identity,
            'journal_rows': journal, 'runtime_events': list(_runtime_events(journal)),
            'legs': legs, 'events': _jsonl_summary(root / 'manager/manager_events.jsonl'),
            'manager_tail': [{'event': row.get('event'), 'state': row.get('state'),
                              'reason': row.get('reason')} for row in last]}


def _inventory(result):
    inventory = result['inventory']
    if not inventory:
        return {'state': 'MISSING',
                'reason': 'no identity-matched inventory.json for this run/task'}
    slots = inventory.get('slots') or []
    states = Counter(str(row.get('state') or 'UNKNOWN') for row in slots if isinstance(row, dict))
    return {'state': 'PRESENT', 'source': inventory.get('source'),
            'recognition_method': inventory.get('recognition_method'),
            'confidence': None if all(row.get('confidence') is None for row in slots) else 'UNEXPECTED',
            'coverage': inventory.get('coverage'),
            'verification_anomalies': inventory.get('verification_anomalies', []),
            'states': dict(sorted(states.items())),
            'slots': [{'slot_id': row.get('slot_id'), 'state': row.get('state'),
                       'object_id': row.get('object_id'), 'marker_id': row.get('marker_id'),
                       'unknown_reason': row.get('unknown_reason'),
                       'verification_w268': row.get('verification_w268'),
                       'observation_source': row.get('observation_source')}
                      for row in slots if isinstance(row, dict)],
            'note': 'UNKNOWN is preserved; no accuracy is derived from these records.'}


def _mission_end(rows):
    """Return (found, state) for the last MISSION_END row in the journal."""
    found = None
    for row in rows:
        if row.get('event') == 'MISSION_END':
            found = row
    return bool(found), (found or {}).get('state')


def _task_record_gaps(result, assessment):
    """Per-task record gaps as (area, reason) with the same wording as missing."""
    gaps = []
    found_end, _ = _mission_end(result['journal_rows'])
    if not found_end:
        gaps.append(('mission_end', 'no MISSION_END event; mission end unverified'))
    if not result['legs']:
        gaps.append(('navigation_legs',
                     'no leg_*.json; arrival cannot be verified from records'))
    if not result['engine_summary']:
        gaps.append(('engine_summary',
                     'manager summary missing or bound to another run/task'))
    if assessment['home'] == 'MISSING':
        gaps.append(('home', 'successful HOME leg or HOME_RESULT evidence missing'))
    if not assessment['observation_complete'] and assessment['verdict'] == 'INCOMPLETE_RECORDS':
        gaps.append(('observation', 'required station observation evidence missing'))
    if not assessment['inventory_ok']:
        gaps.append(('inventory', 'inventory missing or bound to another run/task'))
    return gaps


def _leg_ok(leg):
    if leg.get('already_at_station') is True:
        return True
    return leg.get('ok') is True and leg.get('action_terminal_status') == 4


def _final_attempts(legs):
    """Last recorded attempt per destination; earlier retries do not decide it."""
    final = {}
    for leg in legs:
        name = str(leg.get('to') or '')
        if name not in final or leg.get('leg_number', 0) >= final[name].get('leg_number', 0):
            final[name] = leg
    return final


def _identity_problems(run, status, cleanup, preflight, latest, task_ids):
    """Records that exist but belong to another run/task are never used."""
    problems = []
    if cleanup and cleanup.get('run_id') not in (None, run.name):
        problems.append({'area': 'cleanup_identity', 'reason':
                         'cleanup.json belongs to another run; close-out is unverified'})
    if preflight and preflight.get('run_id') not in (None, run.name):
        problems.append({'area': 'preflight_identity', 'reason':
                         'c2-preflight.json belongs to another run'})
    if latest and latest.get('run_id') not in (None, run.name):
        problems.append({'area': 'telemetry_identity', 'reason':
                         'telemetry/latest.json belongs to another run'})
    if status:
        task_id = status.get('task_id')
        if task_id not in (None, '') and task_id not in task_ids:
            problems.append({'area': 'patrol_status_identity', 'reason':
                             'control/patrol_status.json references an unknown task'})
    return problems


def _stop_evidence(stop):
    """Classify the existing STOP proof. Never treats a request as standstill."""
    if not stop:
        return {'status': 'MISSING', 'reason': 'no control/cancel_result.json (STOP proof absent)'}
    phase = stop.get('phase')
    quiet = stop.get('quiet') or {}
    remaining = stop.get('remaining_active') or []
    issues = stop.get('issues') or []
    if stop.get('ok') is False or phase == 'STOP_FAILED':
        return {'status': 'FAILED', 'reason':
                f'STOP reported failure (phase={phase!r}, error={stop.get("error")!r})'}
    if remaining:
        return {'status': 'FAILED', 'reason': 'STOP left active motion items: %s' % (remaining,)}
    if issues:
        return {'status': 'FAILED', 'reason': 'STOP issues recorded: %s' % (issues,)}
    if phase != 'STOPPED_SETTLED' or stop.get('ok') is not True:
        return {'status': 'MISSING', 'reason':
                f'STOP phase {phase!r} is not STOPPED_SETTLED; standstill unverified'}
    window = quiet.get('window_s')
    movement = quiet.get('gt_max_displacement_m')
    gt_samples = quiet.get('gt_samples')
    odom_samples = quiet.get('odom_samples')
    if not all(number(value) and value >= 0 for value in (window, movement)):
        return {'status': 'MISSING', 'reason': 'STOP proof has no quiet measurement'}
    if type(gt_samples) is not int or type(odom_samples) is not int \
            or min(gt_samples, odom_samples) < STANDSTILL_MIN_SAMPLES:
        return {'status': 'MISSING', 'reason': 'STOP proof has too few samples'}
    if window < STANDSTILL_WINDOW_S:
        return {'status': 'MISSING', 'reason': 'STOP quiet window shorter than 2.0 s'}
    if movement >= STANDSTILL_DISPLACEMENT_M:
        return {'status': 'FAILED', 'reason':
                f'robot moved {movement} m after STOP (limit {STANDSTILL_DISPLACEMENT_M} m)'}
    return {'status': 'CONFIRMED', 'reason': None}


def _task_verdict(result, observation, inventory, standstill, run_failures,
                  identity_problems):
    """Per-task verdict plus the reasons behind it.

    FAILED > INCOMPLETE_RECORDS > PARTIAL > COMPLETE. A manager claiming
    COMPLETED never overrides its own contradictory records.
    """
    report = result['report']
    summary = result['engine_summary']
    manager = summary.get('manager') or {}
    state = report.get('state')
    manager_state = summary.get('state') or manager.get('state')
    legs = result['legs']
    final = _final_attempts(legs)
    station_final = {name: leg for name, leg in final.items() if str(name).upper() != 'HOME'}
    home_leg = final.get('HOME') or final.get('home')
    failed_final = [name for name, leg in station_final.items() if not _leg_ok(leg)]
    events = result['runtime_events']
    skipped = {row['station'] for row in events if row['event'] == 'STATION_SKIPPED'
               and isinstance(row['station'], str)}
    failed_stations = sorted(set(manager.get('failed') or []) | set(failed_final) | skipped)
    home_event = next((row for row in reversed(events)
                       if row['event'] == 'HOME_RESULT' and row['ok'] is not None), {})
    home_summary = summary.get('home_leg') or {}
    requested = (report.get('navigation') or {}).get('requested_visits')
    requested = requested if type(requested) is int else None
    journey_failed = bool(failed_stations)
    home_failed = ((home_leg is not None and not _leg_ok(home_leg))
                   or home_event.get('ok') is False or home_summary.get('ok') is False)
    home_confirmed = not home_failed and (bool(home_leg and _leg_ok(home_leg))
                                         or home_event.get('ok') is True)
    home_missing = not home_confirmed and not home_failed
    if home_failed:
        journey_failed = True
        failed_stations = sorted(set(failed_stations) | {'HOME'})

    found_end, end_state = _mission_end(result['journal_rows'])
    attempted = observation.get('attempted_windows')
    completed = observation.get('completed_windows')
    observation_complete = (type(attempted) is int and type(completed) is int
                            and attempted > 0 and completed == attempted)
    windows = (report.get('observation') or {}).get('windows')
    if isinstance(windows, list) and windows:
        last_windows = {}
        for window in windows:
            if isinstance(window, dict) and isinstance(window.get('station'), str):
                last_windows[window['station']] = window
        required_stations = set(station_final) - skipped
        observation_complete = bool(required_stations) and all(
            name in last_windows and last_windows[name].get('ok') is True
            and last_windows[name].get('paused') is not True
            and last_windows[name].get('stopped') is not True
            for name in required_stations
        )
    inventory_ok = inventory['state'] == 'PRESENT'
    expected = max([value for value in (requested, len(station_final)) if value is not None],
                   default=0)
    arrived = len(station_final) - len(failed_final)
    claimed_complete = 'COMPLETED' in (state, manager_state)

    partial_terminal = state in TERMINAL_PARTIAL or manager_state in TERMINAL_PARTIAL
    declared_partial = partial_terminal and end_state in TERMINAL_PARTIAL
    fail_reasons = []
    if 'FAILED' in (state, manager_state):
        fail_reasons.append('task report or manager records FAILED')
    if home_failed or (journey_failed and not declared_partial):
        fail_reasons.append('navigation evidence shows failed legs/stations')
    if manager.get('failed') and not declared_partial:
        fail_reasons.append('manager records failed stations: %s' % (manager.get('failed'),))
    if claimed_complete and skipped:
        fail_reasons.append('task claims COMPLETED but records skipped stations')
    if claimed_complete and type(attempted) is int and type(completed) is int and completed < attempted:
        fail_reasons.append('task claims COMPLETED but observation windows are incomplete')
    if claimed_complete and report.get('return_home') is False:
        fail_reasons.append('task claims COMPLETED but return_home is false')
    if found_end and end_state == 'FAILED':
        fail_reasons.append('MISSION_END records FAILED')
    terminal_states = {'COMPLETED', 'FAILED', *TERMINAL_PARTIAL}
    declared = {s for s in (state, manager_state, end_state) if s in terminal_states}
    declared.update(row['state'] for row in result['journal_rows']
                    if row.get('event') == 'MISSION_END' and row.get('state') in terminal_states)
    if len(declared) > 1:
        fail_reasons.append('task and MISSION_END terminal states conflict: ' + ', '.join(sorted(declared)))
    fail_reasons += run_failures

    missing_reasons = []
    if not found_end:
        missing_reasons.append('no MISSION_END event; mission end unverified')
    elif end_state not in terminal_states:
        missing_reasons.append('MISSION_END terminal state missing or unrecognized')
    if not legs:
        missing_reasons.append('no leg_*.json; arrival cannot be verified from records')
    elif arrived < expected and claimed_complete:
        missing_reasons.append(f'task claims COMPLETED but only {arrived} of {expected} '
                               'stations have a successful final leg')
    elif arrived < expected and not partial_terminal:
        missing_reasons.append(f'only {arrived} of {expected} stations have a successful '
                               'final leg and the mission did not end in a partial terminal state')
    if home_missing:
        missing_reasons.append('successful HOME leg or HOME_RESULT evidence missing')
    if partial_terminal and (type(completed) is not int or completed <= 0 or arrived <= 0):
        missing_reasons.append('partial mission has no confirmed completed observation')
    if not inventory_ok:
        missing_reasons.append('inventory missing or bound to another run/task')
    if not result['engine_summary']:
        missing_reasons.append('manager summary missing or bound to another run/task')
    if type(attempted) is not int or type(completed) is not int:
        missing_reasons.append('observation window counters missing')
    elif claimed_complete and not observation_complete:
        missing_reasons.append('required station observation evidence missing')
    if standstill['status'] == 'MISSING':
        missing_reasons.append(standstill['reason'])
    missing_reasons += [item['reason'] for item in identity_problems]

    if fail_reasons:
        verdict = 'FAILED'
    elif missing_reasons:
        verdict = 'INCOMPLETE_RECORDS'
    elif claimed_complete and station_final and not failed_stations and home_confirmed \
            and observation_complete and inventory_ok:
        verdict = 'COMPLETE'
    elif partial_terminal:
        verdict = 'PARTIAL'
    else:
        verdict = 'INCOMPLETE_RECORDS'
    return {'verdict': verdict, 'state': state, 'manager_state': manager_state,
            'claimed_complete': claimed_complete, 'failed_stations': failed_stations,
            'inventory_ok': inventory_ok, 'observation_complete': observation_complete,
            'arrived': arrived, 'expected': expected,
            'home': ('FAILED' if home_failed else 'MISSING' if home_missing
                     else 'YES'),
            'mission_end': end_state if found_end else None,
            'reasons': list(dict.fromkeys(fail_reasons + missing_reasons))}


def journey_complete(station_final, home_leg, returned):
    """Every recorded station leg succeeded and the required return arrived."""
    if not station_final or any(not _leg_ok(leg) for leg in station_final.values()):
        return False
    return bool(home_leg and _leg_ok(home_leg)) if returned else True


def _dynamic_obstacle(run):
    """Read-only summary of dynamic obstacle & Nav2 detour evidence for this run."""
    demo = read(run / 'telemetry/obstacle_demo.json')
    if not isinstance(demo, dict) or demo.get('run_id') != run.name:
        return None
    timeline = [row for row in (demo.get('timeline') or []) if isinstance(row, dict)]
    if not timeline and not demo.get('pose_confirmed') and demo.get('status') in (None, 'IDLE'):
        return None
    spawn_ev = next((r for r in timeline if r.get('event') == 'obstacle_spawned'), {})
    lidar_ev = next((r for r in timeline if r.get('lidar_confirmed') is True), {})
    cost_ev = next((r for r in timeline if r.get('costmap_confirmed') is True), {})
    rem_ev = next((r for r in timeline if r.get('event') == 'obstacle_removed'), {})
    clr_ev = next((r for r in timeline if r.get('event') == 'costmap_cleared'), {})
    pose_map = demo.get('pose_map') or demo.get('removed_pose_map')
    pose_world = demo.get('pose_world')
    if pose_world is None and isinstance(pose_map, list) and len(pose_map) == 2:
        offset = demo.get('map_offset') or [2.6, 0.0]
        if isinstance(offset, list) and len(offset) == 2:
            pose_world = [round(float(pose_map[0]) - float(offset[0]), 3),
                          round(float(pose_map[1]) - float(offset[1]), 3), 0.0]
    info = {
        'run_id': run.name,
        'entity': demo.get('entity'),
        'status': demo.get('status'),
        'pose_map': pose_map,
        'pose_world': pose_world,
        'pose_confirmed': bool(demo.get('pose_confirmed') or spawn_ev.get('pose_confirmed')),
        'lidar_confirmed': bool(demo.get('lidar_confirmed') or lidar_ev.get('lidar_confirmed')),
        'scan_sequence': demo.get('scan_sequence') or lidar_ev.get('scan_sequence'),
        'costmap_before': demo.get('costmap_before'),
        'costmap_confirmed': bool(demo.get('costmap_confirmed') or cost_ev.get('costmap_confirmed')),
        'costmap_sequence': demo.get('costmap_sequence') or cost_ev.get('costmap_sequence'),
        'lethal_cells': demo.get('lethal_cells') or cost_ev.get('lethal_cells'),
        'verified_absent': bool(demo.get('verified_absent') or rem_ev.get('verified_absent')),
        'costmap_cleared': bool(demo.get('costmap_cleared') or clr_ev.get('costmap_cleared')),
        'costmap_cleared_sequence': demo.get('costmap_cleared_sequence') or clr_ev.get('costmap_cleared_sequence'),
        'lethal_cells_after_remove': (demo.get('lethal_cells_after_remove')
                                      if demo.get('lethal_cells_after_remove') is not None
                                      else clr_ev.get('lethal_cells_after_remove')),
        'detour': None,
    }
    detour = read(run / 'telemetry/obstacle_detour.json')
    if isinstance(detour, dict) and detour.get('run_id') == run.name:
        det = {
            'phase': detour.get('phase'),
            'target': detour.get('target'),
            'old_leg': detour.get('old_leg'),
            'new_leg': detour.get('new_leg'),
            'old_plan_hash': detour.get('old_plan_hash'),
            'new_plan_hash': detour.get('new_plan_hash'),
            'old_path_length_m': None,
            'new_path_length_m': None,
            'trajectory_length_m': None,
            'min_dist_to_obs_m': None,
        }
        for leg_key, out_key in (('old_leg', 'old_path_length_m'), ('new_leg', 'new_path_length_m')):
            fname = detour.get(leg_key)
            if isinstance(fname, str):
                matches = sorted((run / 'tasks').glob(f'*/patrol/{fname}')) if (run / 'tasks').is_dir() else []
                if matches:
                    doc = read(matches[0])
                    plen = (doc.get('plan') or {}).get('path_length_m')
                    if type(plen) in (int, float):
                        det[out_key] = round(float(plen), 3)
                    if leg_key == 'new_leg':
                        tlen = doc.get('trajectory_length_m')
                        if type(tlen) in (int, float):
                            det['trajectory_length_m'] = round(float(tlen), 3)
                        traj = doc.get('trajectory') or []
                        if pose_map and len(pose_map) == 2 and traj:
                            dists = [math.hypot(pt[0] - pose_map[0], pt[1] - pose_map[1])
                                     for pt in traj if isinstance(pt, (list, tuple)) and len(pt) >= 2]
                            if dists:
                                det['min_dist_to_obs_m'] = round(min(dists), 3)
        info['detour'] = det
    return info


def _rechecks(run, tasks):
    """Read-only summary of Chinese reinspection receipts bound to this run."""
    folder = run / 'control/recheck'
    if not folder.is_dir():
        return []
    inv_by_task = {
        row['task_id']: {s.get('slot_id'): s for s in (row.get('inventory') or {}).get('slots', [])
                         if isinstance(s, dict) and s.get('slot_id')}
        for row in tasks
    }
    state_by_task = {row['task_id']: row.get('state') for row in tasks}
    rows = []
    for path in sorted(folder.glob('*.json')):
        rec = read(path)
        if not isinstance(rec, dict) or rec.get('run_id') != run.name:
            continue
        tid = rec.get('task_id')
        intent = rec.get('intent') or {}
        t_results = intent.get('target_results') or []
        skipped = [
            {'slot_id': r.get('slot_id'), 'skip_reason': r.get('skip_reason'), 'status': r.get('status')}
            for r in t_results if isinstance(r, dict) and r.get('disposition') == 'SKIPPED'
        ]
        planned = [r.get('slot_id') for r in t_results if isinstance(r, dict) and r.get('disposition') == 'PLANNED']
        slot_map = inv_by_task.get(tid, {})
        observed = [
            {'slot_id': sid,
             'state': (slot_map.get(sid) or {}).get('state'),
             'object_id': (slot_map.get(sid) or {}).get('object_id'),
             'marker_id': (slot_map.get(sid) or {}).get('marker_id')}
            for sid in planned
        ]
        rows.append({
            'run_id': run.name,
            'task_id': tid,
            'source_task_id': rec.get('source_task_id'),
            'preview_id': rec.get('route_preview_id'),
            'origin': rec.get('origin'),
            'text': rec.get('text'),
            'requested_count': intent.get('requested_count'),
            'reason_filters': intent.get('reason_filters') or [],
            'planned_slots': planned,
            'skipped_slots': skipped,
            'terminal_state': state_by_task.get(tid),
            'observed_results': observed,
        })
    return rows


def collect(run):
    run = Path(run).resolve()
    meta = read(run / 'run_meta.json')
    if not meta or meta.get('run_id') != run.name:
        raise ValueError(f"运行记录缺失或 run_id 不一致：{run / 'run_meta.json'}")
    reports = []
    missing = []
    identity_problems = []
    if (run / 'tasks').is_dir():
        for root in sorted((run / 'tasks').iterdir()):
            if root.is_dir() and TASK_ID.fullmatch(root.name):
                if (root / 'report.json').is_file():
                    result = _task(run, root.name)
                    if not result['report_identity']:
                        missing.append({'area': 'task_report', 'task_id': root.name,
                                        'reason': 'report.json belongs to another run/task '
                                                  '(not treated as success)'})
                        identity_problems.append({'area': 'task_report_identity',
                                                  'task_id': root.name,
                                                  'reason': 'report.json identity mismatch'})
                        continue
                    reports.append(result)
                    if not result['engine_summary_identity'] and result['engine_summary']:
                        identity_problems.append({'area': 'engine_summary_identity',
                                                  'task_id': root.name,
                                                  'reason': 'engine_summary.json identity mismatch'})
                    if not result['inventory_identity'] and result['inventory']:
                        identity_problems.append({'area': 'inventory_identity',
                                                  'task_id': root.name,
                                                  'reason': 'inventory.json identity mismatch'})
                else:
                    missing.append({'area': 'task_report', 'task_id': root.name,
                                    'reason': 'task directory has no report.json (not treated as success)'})
    cleanup = read(run / 'cleanup.json')
    stop = read(run / 'control/cancel_result.json')
    preflight = read(run / 'c2-preflight.json', 256 * 1024)
    latest = read(run / 'telemetry/latest.json', 1024 * 1024)
    status = read(run / 'control/patrol_status.json')
    vision = _jsonl_summary(run / 'vision/records.jsonl')
    task_ids = [result['task_id'] for result in reports]
    identity_problems += _identity_problems(run, status, cleanup, preflight, latest, task_ids)
    if 'run_id' in stop and stop['run_id'] != run.name:
        stop_check = {'status': 'MISSING', 'reason': 'STOP receipt belongs to another run'}
    else:
        stop_check = _stop_evidence(stop)
    cleanup_bound = cleanup.get('run_id') == run.name
    cleanup_failure = cleanup_bound and bool(cleanup.get('failure') or cleanup.get('stop_error')
                                             or cleanup.get('lock_released_and_reacquired') is False)
    cleanup_pids = cleanup.get('remaining_token_pids')
    cleanup_dirty = cleanup_bound and isinstance(cleanup_pids, list) and bool(cleanup_pids)
    run_failures = []
    launcher = read(run / 'launcher_result.json')
    if launcher and launcher.get('run_id') != run.name:
        missing.append({'area': 'launcher', 'reason': 'launcher result identity mismatch'})
    elif launcher.get('state') == 'FAILED':
        run_failures.append('launcher_result.json records a failed run')
    if cleanup_failure:
        run_failures.append('cleanup.json records a failure or stop_error')
    if cleanup_dirty:
        run_failures.append('cleanup.json reports remaining run-token processes: %s'
                            % (cleanup_pids,))
    if stop_check['status'] == 'FAILED':
        run_failures.append(stop_check['reason'])
    cleanup_confirmed = bool(cleanup.get('run_id') == run.name and cleanup_pids == []
                             and not cleanup_failure)
    if not cleanup:
        missing.append({'area': 'cleanup', 'reason':
                        'cleanup.json absent; close-out and process teardown unverified'})
    elif cleanup.get('run_id') != run.name:
        missing.append({'area': 'cleanup', 'reason':
                        'cleanup.json belongs to another run; close-out unverified'})

    elif not cleanup_confirmed and not (cleanup_dirty or cleanup_failure):
        missing.append({'area': 'cleanup', 'reason': 'run-token process teardown receipt incomplete'})

    tasks = []
    for result in reports:
        report, inv = result['report'], _inventory(result)
        summary = result['engine_summary']
        navigation = report.get('navigation') or {}
        observation = report.get('observation') or {}
        task_row = {
            'task_id': result['task_id'], 'mode': report.get('mode'), 'state': report.get('state'),
            'return_home': bool(report.get('return_home')),
            'navigation': {'arrived_legs': navigation.get('arrived_legs'),
                           'requested_visits': navigation.get('requested_visits'),
                           'recorded_legs': len(result['legs']),
                           'action_succeeded': sum(1 for leg in result['legs']
                                                   if leg['action_terminal_status'] == 4),
                           'already_at_station': sum(1 for leg in result['legs']
                                                     if leg['already_at_station']),
                           'legs': result['legs']},
            'observation': {'attempted_windows': observation.get('attempted_windows'),
                            'completed_windows': observation.get('completed_windows'),
                            'coverage': observation.get('coverage'),
                            'confidence': observation.get('confidence')},
            'manager': {'state': summary.get('state'), 'reason': (summary.get('manager') or {}).get('reason'),
                        'completed': (summary.get('manager') or {}).get('completed'),
                        'failed': (summary.get('manager') or {}).get('failed'),
                        'home_leg': {k: (summary.get('home_leg') or {}).get(k)
                                     for k in ('ok', 'attempts', 'reason')}},
            'inventory': inv, 'events': result['events'],
            'manager_tail': result['manager_tail'], 'runtime_events': result['runtime_events'],
            'observation_windows': observation.get('windows'),
            'report_present': bool(report), 'inventory_present': inv['state'] == 'PRESENT'}
        task_problems = [item for item in identity_problems
                         if item.get('task_id') in (None, result['task_id'])]
        assessment = _task_verdict(result, task_row['observation'], inv, stop_check,
                                   run_failures, task_problems)
        task_row['assessment'] = assessment
        tasks.append(task_row)
        known_areas = {(item['area'], item.get('task_id')) for item in missing}
        for area, reason in _task_record_gaps(result, assessment):
            if (area, result['task_id']) not in known_areas:
                missing.append({'area': area, 'task_id': result['task_id'],
                                'reason': reason})
    for item in identity_problems:
        missing.append({'area': item['area'], 'task_id': item.get('task_id'),
                        'reason': item['reason']})
    if stop_check['status'] == 'MISSING':
        missing.append({'area': 'standstill', 'reason': stop_check['reason']})

    verdicts = [row['assessment']['verdict'] for row in tasks]
    failed_run = bool(run_failures)
    if failed_run or 'FAILED' in verdicts:
        outcome = 'FAILED'
    elif not tasks:
        outcome = 'INCOMPLETE_RECORDS'
        missing.append({'area': 'mission', 'reason': 'no task report in this run'})
    elif missing or 'INCOMPLETE_RECORDS' in verdicts:
        outcome = 'INCOMPLETE_RECORDS'
    elif all(verdict == 'COMPLETE' for verdict in verdicts):
        outcome = 'COMPLETE'
    elif any(verdict == 'PARTIAL' for verdict in verdicts):
        outcome = 'PARTIAL'
    else:
        outcome = 'INCOMPLETE_RECORDS'
    status_reasons = list(run_failures)
    status_reasons += [reason for row in tasks for reason in row['assessment']['reasons']
                       if row['assessment']['verdict'] == 'FAILED']
    status_reasons += [f'{item["area"]}: {item["reason"]}' for item in missing]
    status_reasons = list(dict.fromkeys(status_reasons))

    generated = datetime.now(timezone.utc).isoformat(timespec='seconds')
    manifest = {'schema': SCHEMA, 'run_id': run.name, 'generated_at': generated,
                'run_dir': str(run),
                'source': 'OFFLINE' if meta.get('profile') == 'offline-fixture' else 'LIVE',
                'status': outcome, 'failed_run': failed_run, 'missing': missing,
                'status_reasons': status_reasons,
                'task_ids': [row['task_id'] for row in tasks],
                'counts': {'tasks': len(tasks), 'missing_items': len(missing)},
                'identity_checks': identity_problems,
                'teardown': {'scope': 'RUN_TOKEN_PROCESSES',
                             'system_wide_claim': 'NOT_CLAIMED',
                             'note': 'cleanup covers only this run-token process list; '
                                     'it does not prove the whole machine or ROS graph is empty'},
                'basis': ['report.json state + identity', 'per-station final leg result',
                          'MISSION_END terminal state', 'identity-matched inventory',
                          'existing STOP quiet window', 'same-run cleanup record'],
                'limits': ['Action SUCCEEDED is not an accuracy claim.',
                           'No marker detection rate or slot accuracy is computed here.',
                           'Raw streams and GT are referenced, not copied.',
                           'File existence alone never yields COMPLETE.',
                           'Run-token teardown is not a system-wide shutdown claim.']}
    preview_log = run / 'control/switch-events.jsonl'
    preview_failures = [
        {'task_id': row.get('task_id'), 'utc': row.get('utc'), 'reason': row['error']}
        for row in _manager_journal(preview_log)
        if (row.get('event'), row.get('run_id'), row.get('mode')) == ('task_preview', run.name, 'PATROL')
        and row.get('motion_dispatched') is False and row.get('complete') is False
        and isinstance(row.get('error'), str) and row['error']
    ][-10:]
    task_errors = []
    for result in reports:
        report = result['report']
        if report.get('state') in ('FAILED', 'INCOMPLETE', 'ABORTED_SAFE_HOME'):
            error = report.get('error')
            if isinstance(error, str) and error.strip():
                task_errors.append({'task_id': result['task_id'], 'reason': error.strip()[:1000]})
    if status.get('task_id') in {result['task_id'] for result in reports}:
        for key in ('terminal_reason', 'terminal_note', 'error'):
            reason = status.get(key)
            if status.get('state') in ('FAILED', 'INCOMPLETE', 'ABORTED_SAFE_HOME') and isinstance(reason, str) and reason.strip():
                task_errors.append({'task_id': status['task_id'], 'reason': reason.strip()[:1000]})
    mission = {'schema': SCHEMA + '.mission', 'run_id': run.name, 'status': outcome,
               'preview_failures': preview_failures,
               'task_errors': task_errors,
               'run_state': status.get('state'), 'report_states': dict(Counter(
                   str(row['state']) for row in tasks)),
               'failed_run': failed_run,
               'standstill': {'status': stop_check['status'], 'reason': stop_check['reason']},
               'cleanup': {k: cleanup.get(k)
                           for k in ('run_id', 'failure', 'stop_error', 'remaining_token_pids')},
               'cleanup_present': bool(cleanup),
               'cleanup_status': ('FAILED' if cleanup_dirty or cleanup_failure else
                                  'CONFIRMED' if cleanup_confirmed else 'MISSING'),
               'tasks': [{'task_id': row['task_id'], 'mode': row['mode'], 'state': row['state'],
                          'return_home': row['return_home'], 'manager': row['manager'],
                          'assessment': row['assessment'],
                          'manager_tail': row['manager_tail'],
                          'runtime_events': row['runtime_events'],
                          'observation_windows': row['observation_windows']} for row in tasks],
               'rechecks': _rechecks(run, tasks)}
    navigation = {'schema': SCHEMA + '.navigation', 'run_id': run.name,
                  'tasks': [{'task_id': row['task_id'], **row['navigation']} for row in tasks],
                  'dynamic_obstacle': _dynamic_obstacle(run),
                  'note': 'terminal_status 4 is Nav2 SUCCEEDED, not precision; '
                          'only the final attempt per station decides arrival.'}
    vision = {'schema': SCHEMA + '.vision', 'run_id': run.name,
              'vision_records': vision,
              'tasks': [{'task_id': row['task_id'], **row['observation']} for row in tasks],
              'confidence': None, 'marker_detection_rate': None,
              'note': 'UNKNOWN / NOT_DETECTED is not a successful identification.'}
    inventory = {'schema': SCHEMA + '.inventory', 'run_id': run.name,
                 'tasks': [{'task_id': row['task_id'], **row['inventory']} for row in tasks]}
    safety = {'schema': SCHEMA + '.safety', 'run_id': run.name,
              'stop': {'phase': stop.get('phase'), 'ok': stop.get('ok'),
                       'error': stop.get('error'), 'quiet': stop.get('quiet'),
                       'active_before': stop.get('active_before'),
                       'remaining_active': stop.get('remaining_active'),
                       'cmd_vel_publishers': stop.get('cmd_vel_publishers'),
                       'issues': stop.get('issues')},
              'standstill': stop_check,
              'preflight': {'present': bool(preflight), 'ok': preflight.get('ok'),
                            'failed': preflight.get('failed'),
                            'costmap_unfrozen': ((preflight.get('checks') or {}).get('costmap_unfrozen') or {})},
              'collision_monitor': (latest.get('safety') or {}),
              'teardown': manifest['teardown'],
              'note': 'STOPPED means cancellation + state commit; only a quiet window '
                      'with GT samples supports physical standstill. Close-out covers '
                      'this run token only, never the whole system.'}
    sources = [run / 'run_meta.json', run / 'launcher_result.json', run / 'cleanup.json', run / 'control/cancel_result.json',
               run / 'c2-preflight.json', run / 'control/patrol_status.json', preview_log,
               run / 'telemetry/latest.json', run / 'vision/records.jsonl', run / 'gt.jsonl']
    for opt in (run / 'telemetry/obstacle_demo.json', run / 'telemetry/obstacle_detour.json'):
        if opt.is_file():
            sources.append(opt)
    sources += _files(run / 'control/recheck', '*.json')
    for result in reports:
        root = run / 'tasks' / result['task_id']
        sources += [root / 'report.json', root / 'inventory.json', root / 'engine_summary.json',
                    root / 'manager/manager_events.jsonl']
        sources += _files(root / 'patrol', 'leg_*.json')
    index = {'schema': SCHEMA + '.index', 'run_id': run.name,
             'sources': [{'path': _rel(run, path), 'exists': path.is_file(),
                          'bytes': path.stat().st_size if path.is_file() else None,
                          'mtime': path.stat().st_mtime if path.is_file() else None,
                          'sha256': _sha(path) if path.is_file() else None}
                         for path in sources],
             'policy': 'existing raw evidence stays in place; only small files are hashed'}
    return {'manifest.json': manifest, 'mission_summary.json': mission,
            'navigation_summary.json': navigation, 'vision_summary.json': vision,
            'inventory_result.json': inventory, 'safety_summary.json': safety,
            'evidence_index.json': index}


def emit(run, out_root):
    from tempfile import TemporaryDirectory
    run = Path(run).resolve()
    target = Path(out_root).resolve() / run.name
    target.parent.mkdir(parents=True, exist_ok=True)
    lock = target.with_name(f'.{target.name}.publish')
    if target.exists() or target.is_symlink():
        raise FileExistsError(f'报告目录已存在：{target}')
    lock.mkdir()
    try:
        with TemporaryDirectory(prefix=f'.{target.name}.', dir=target.parent) as temporary:
            staging = Path(temporary) / 'report'
            manifest, files = _write_report(run, staging)
            if target.exists() or target.is_symlink():
                raise FileExistsError(f'报告目录已存在：{target}')
            staging.rename(target)
            return target, manifest, [str(target / name) for name in files]
    finally:
        lock.rmdir()


def _write_report(run, target):
    from readable_report import render_documents
    import re
    import shutil
    run = Path(run).resolve()
    documents = collect(run)
    target.mkdir(parents=True)
    written = []
    # Raw frames are named <task_id>_<observation>_<visit>_<frame>.jpg.
    # Copy one representative frame per recorded observation, never a different run.
    photos = []
    seen = set()
    task_ids = set(documents['manifest.json']['task_ids'])
    pattern = re.compile(r'^([0-9a-f]{32})_(obs_[A-Za-z0-9]+)_(\d+)_(\d+)\.jpg$', re.I)
    for source in sorted((run / 'patrol/raw').glob('*.jpg')):
        match = pattern.fullmatch(source.name)
        if not match or match.group(1) not in task_ids or source.is_symlink():
            continue
        key = (match.group(1), match.group(2), match.group(3))
        if key in seen:
            continue
        seen.add(key)
        dest = target / 'photos' / source.name
        dest.parent.mkdir(exist_ok=True)
        shutil.copyfile(source, dest)
        photos.append({'task_id': match.group(1), 'observation': match.group(2),
                       'visit': int(match.group(3)), 'path': 'photos/' + source.name})
        written.append(dest.relative_to(target))
    documents['vision_summary.json']['report_photos'] = photos
    for name, document in documents.items():
        path = target / name
        with path.open('x', encoding='utf-8', newline='\n') as stream:
            json.dump(document, stream, ensure_ascii=False, allow_nan=False, indent=2)
            stream.write('\n')
        written.append(path.relative_to(target))
    for name, text in render_documents(documents).items():
        path = target / name
        with path.open('x', encoding='utf-8', newline='\n') as stream:
            stream.write(text)
        written.append(path.relative_to(target))
    return documents['manifest.json'], written


def main(argv=None):
    parser = argparse.ArgumentParser(description='Collect W2.67-25 run evidence (read-only source).')
    parser.add_argument('run')
    parser.add_argument('--out', required=True, help='new evidence root; run/<run_id>/ is created')
    args = parser.parse_args(argv)
    try:
        target, manifest, _ = emit(args.run, args.out)
    except (OSError, ValueError) as error:
        print(json.dumps({'ok': False, 'error': f'{type(error).__name__}: {error}'}, ensure_ascii=False))
        return 1
    print(json.dumps({'ok': True, 'out': str(target), 'status': manifest['status'],
                      'missing': len(manifest['missing'])}, ensure_ascii=False))
    return 0


if __name__ == '__main__':
    raise SystemExit(main())

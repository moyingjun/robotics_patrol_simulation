"""Synthetic run directories for collector regression cases.

Each case is a small, self-contained run tree with the same file layout the
W2.67-17-B stack produces. No ROS, Gazebo or historical evidence is touched.
"""
from pathlib import Path
import json

TASK = 'a' * 32
RUN = 'offline_regression_run'
HOME = 'b' * 32

CASES = ('complete_clean', 'partial_stopped', 'navigation_failure_missing_evidence',
         'stop_failed_remaining_pids', 'missing_evidence_only')


def _write(path, value):
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(value, ensure_ascii=False, indent=2) + '\n', encoding='utf-8')


def _jsonl(path, rows):
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(''.join(json.dumps(row, ensure_ascii=False) + '\n' for row in rows),
                    encoding='utf-8')


def _leg(root, name, to, ok=True, status=4):
    _write(root / 'tasks' / TASK / 'patrol' / name,
           {'to': to, 'ok': ok, 'action': {'accepted': True, 'terminal_status': status}})


def build(root, case):
    if case not in CASES:
        raise ValueError(f'unknown case {case}')
    root = Path(root).resolve() / case / 'run' / RUN
    partial = case == 'partial_stopped'
    report_state = 'STOPPED' if partial else 'COMPLETED'
    _write(root / 'run_meta.json', {'run_id': RUN, 'profile': 'offline-fixture', 'state': 'READY'})
    _write(root / 'tasks' / TASK / 'report.json', {
        'run_id': RUN, 'task_id': TASK, 'state': report_state, 'mode': 'PATROL',
        'return_home': True,
        'navigation': {'requested_visits': 2 if partial else 1, 'arrived_legs': 1},
        'observation': {'attempted_windows': 1, 'completed_windows': 1,
                        'coverage': {'target_slots': 2, 'observed_slots': 2,
                                     'decided_slots': 2, 'unknown_slots': 0}}})
    _write(root / 'tasks' / TASK / 'inventory.json', {
        'run_id': RUN, 'task_id': TASK, 'source': 'LIVE_ARUCO', 'confidence': None,
        'recognition_method': 'ArUco markers with image-time TF and slot attribution',
        'coverage': {'target_slots': 2, 'observed_slots': 2, 'decided_slots': 2,
                     'unknown_slots': 0},
        'slots': [{'slot_id': 'A1-L1-C1', 'state': 'OCCUPIED', 'object_id': 'BIN-901',
                   'marker_id': 20, 'confidence': None},
                  {'slot_id': 'A1-L1-C2', 'state': 'EMPTY', 'object_id': None,
                   'marker_id': None, 'confidence': None}]})
    _write(root / 'tasks' / TASK / 'engine_summary.json', {
        'run_id': RUN, 'task_id': TASK, 'state': report_state,
        'manager': {'state': report_state, 'completed': ['obs_A1'], 'failed': []},
        'home_leg': {'ok': True, 'attempts': 1,
                     'reason': 'operator_stop' if partial else 'mission_end'}})
    events = [{'event': 'MISSION_START', 'state': None},
              {'event': 'STATION_DONE', 'state': None}]
    _leg(root, 'leg_01_obs_A1.json', 'obs_A1')
    _leg(root, 'leg_02_HOME.json', 'HOME')

    if case == 'navigation_failure_missing_evidence':
        # CTO negative case 1: a failed leg (Action status 6), no MISSION_END,
        # no STOP proof and no cleanup still produced COMPLETE before the fix.
        _leg(root, 'leg_02_HOME.json', 'HOME', ok=False, status=6)
    else:
        events.append({'event': 'PHASE', 'state': None, 'now': report_state})
        events.append({'event': 'MISSION_END', 'state': report_state, 'reason': None})

    if case == 'stop_failed_remaining_pids':
        # CTO negative case 2: STOP_FAILED and remaining token PIDs still
        # produced COMPLETE before the fix when cleanup.stop_error was absent.
        _write(root / 'control' / 'cancel_result.json', {
            'ok': False, 'phase': 'STOP_FAILED', 'error': 'goal cancellation unconfirmed',
            'remaining_active': [['/navigate_to_pose', HOME]], 'issues': ['cancel_unconfirmed']})
        _write(root / 'cleanup.json', {'run_id': RUN, 'failure': None, 'stop_error': None,
                                       'remaining_token_pids': [123]})
    elif case in ('missing_evidence_only', 'navigation_failure_missing_evidence'):
        # The task records are valid; the end/standstill/close-out evidence is
        # absent, so the run must not be called COMPLETE.
        pass
    else:
        _write(root / 'control' / 'cancel_result.json', {
            'ok': True, 'phase': 'STOPPED_SETTLED', 'active_before': [],
            'remaining_active': [], 'issues': [],
            'quiet': {'window_s': 2.0, 'gt_max_displacement_m': 0.0,
                      'gt_final_displacement_m': 0.0, 'gt_max_yaw_delta_rad': 0.0,
                      'odom_samples': 40, 'gt_samples': 80}})
        _write(root / 'cleanup.json', {'run_id': RUN, 'failure': None, 'stop_error': None,
                                       'remaining_token_pids': []})
    _jsonl(root / 'tasks' / TASK / 'manager/manager_events.jsonl', events)
    return root

"""Plain-language Chinese report rendered from the evidence collector documents.

The JSON documents produced by evidence.collect() stay authoritative, including
the verdict and its reasons. This module only formats them: the main report
avoids status codes, internal ids and technical fields; the technical appendix
keeps the full trace.

Verdict vocabulary from evidence.py:
  COMPLETE            every check and the return home succeeded
  PARTIAL             mission ended intentionally incomplete
  FAILED              navigation / STOP / close-out evidence shows failure
  INCOMPLETE_RECORDS  required end, standstill or close-out evidence missing
"""
from datetime import datetime, timedelta, timezone

MAIN_REPORT = 'report_zh.md'
TECHNICAL_REPORT = 'technical_details_zh.md'

BEIJING = timezone(timedelta(hours=8))

VERDICT_TITLE = {
    'COMPLETE': '本次巡检已完成',
    'PARTIAL': '本次巡检只完成了一部分',
    'FAILED': '本次巡检没有完成',
    'INCOMPLETE_RECORDS': '记录不完整，无法确认本次巡检是否完成',
}

FAILURE_TEXT = {
    'navigation evidence shows failed legs/stations': '有检查点没有成功到达',
    'manager records failed stations': '巡检管理系统记录了未完成的检查点',
    'task report or manager records FAILED': '任务记录显示本次巡检失败',
    'task claims COMPLETED but navigation evidence shows failed legs/stations':
        '任务记录写着完成，但导航记录显示有检查点没有到达',
    'task claims COMPLETED but observation windows are incomplete':
        '任务记录写着完成，但部分观察拍摄没有完成',
    'task claims COMPLETED but return_home is false': '任务记录写着完成，但没有返航',
    'MISSION_END records FAILED': '任务结束记录显示失败',
}

MISSING_TEXT = {
    'task_report': '任务结果记录',
    'navigation_legs': '导航路线记录',
    'inventory': '货位检查记录',
    'engine_summary': '任务总结记录',
    'mission': '任务结果记录',
    'mission_end': '任务结束记录',
    'standstill': '停稳检查记录',
    'cleanup': '收尾记录',
    'home': 'HOME 到达记录',
    'task_report_identity': '任务结果记录（与其他运行不符）',
    'engine_summary_identity': '任务总结记录（与其他运行不符）',
    'inventory_identity': '货位检查记录（与其他运行不符）',
    'cleanup_identity': '收尾记录（与其他运行不符）',
    'cleanup_failure': '收尾记录显示失败',
    'cleanup_pids': '收尾后仍有进程残留',
    'preflight_identity': '启动前检查（与其他运行不符）',
    'telemetry_identity': '运行遥测记录（与其他运行不符）',
    'patrol_status_identity': '巡检状态记录（与其他运行不符）',
}

SLOT_TEXT = {'OCCUPIED': '有货物', 'EMPTY': '空置'}


def _object(value):
    return value if isinstance(value, dict) else {}


def _rows(value):
    return [row for row in value if isinstance(row, dict)] if isinstance(value, list) else []


def _list(value):
    return value if isinstance(value, list) else []


def _number(value):
    return value if type(value) in (int, float) else None


def _int(value):
    return value if type(value) is int else None


def _cell(value):
    if value is None:
        return 'null'
    if isinstance(value, bool):
        return 'true' if value else 'false'
    if isinstance(value, float):
        return f'{value:.6g}'
    return str(value).replace('|', '\\|').replace('\n', ' ')


NAV_REASONS = {
    'STALLED_STATIONARY': '长时间停滞',
    'STALLED_NO_DISPLACEMENT': '持续运行但无有效位移',
    'COLLISION_MONITOR_STOP': '碰撞监控拦截',
    'PLANNING_FAILED': '当前路线审核或规划失败',
    'route_invalidated': '现场障碍使原路径失效',
    'NAV_TIMEOUT': '导航超时',
}
NAV_STRATEGIES = {
    'REPLAN': '重新规划',
    'DYNAMIC_REPLAN': '动态绕行',
    'LEFT': '尝试左侧备用观察位',
    'RIGHT': '尝试右侧备用观察位',
    'APPROACH_THEN_HOME': '先到接近位再返航',
}


def _table(headers, rows):
    lines = ['| ' + ' | '.join(headers) + ' |',
             '|' + '|'.join('---' for _ in headers) + '|']
    lines += ['| ' + ' | '.join(_cell(value) for value in row) + ' |' for row in rows]
    return lines


def _beijing(value):
    if not value:
        return None
    try:
        moment = datetime.fromisoformat(str(value).replace('Z', '+00:00'))
    except ValueError:
        return None
    if moment.tzinfo is None:
        moment = moment.replace(tzinfo=timezone.utc)
    return moment.astimezone(BEIJING)


def _stamp(value):
    if value is None:
        return '未记录'
    return f'{value.year}年{value.month}月{value.day}日 {value.hour:02d}:{value.minute:02d}'


def _place(value):
    text = str(value or '').strip()
    if not text:
        return '未知地点'
    if text.upper() == 'HOME':
        return '出发点'
    for prefix in ('view:', 'obs_', 'OBS_'):
        if text.startswith(prefix):
            text = text[len(prefix):]
    text = {'A1': 'A', 'A2': 'B', 'B2': 'C', 'B1': 'D'}.get(text, text)
    return f'{text.replace("_", " ")} 观察点'


def _seconds(value):
    number = _number(value)
    if number is None:
        return '几'
    if abs(number - round(number)) < 0.05:
        return str(int(round(number)))
    return f'{number:.1f}'.rstrip('0').rstrip('.')


def _leg_ok(leg):
    if leg.get('already_at_station') is True:
        return True
    return leg.get('ok') is True and leg.get('action_terminal_status') == 4


def _slots_counts(inventory_tasks):
    states = {}
    for task in inventory_tasks:
        for slot in _rows(task.get('slots')):
            slot_id = slot.get('slot_id')
            if not slot_id:
                continue
            state = str(slot.get('state') or 'UNKNOWN').upper()
            if slot_id not in states or states[slot_id] == 'UNKNOWN':
                states[slot_id] = state
            elif state != 'UNKNOWN' and states[slot_id] != state:
                states[slot_id] = 'CONFLICT'
    counts = {'total': len(states), 'occupied': 0, 'empty': 0, 'unknown': 0}
    for state in states.values():
        if state == 'OCCUPIED':
            counts['occupied'] += 1
        elif state == 'EMPTY':
            counts['empty'] += 1
        else:
            counts['unknown'] += 1
    return counts


def _navigation(documents):
    tasks = _rows(_object(documents.get('navigation_summary.json')).get('tasks'))
    legs = [leg for task in tasks for leg in _rows(task.get('legs'))]
    stations = []
    for task in tasks:
        final = {str(leg.get('to') or ''): leg for leg in _rows(task.get('legs'))}
        stations.extend(leg for name, leg in final.items() if name and name.upper() != 'HOME')
    mission = _object(documents.get('mission_summary.json'))
    home_results = [_object(task.get('assessment')).get('home')
                    for task in _rows(mission.get('tasks'))]
    failed = [leg for leg in stations if not _leg_ok(leg)]
    requested = sum(_int(task.get('requested_visits')) or 0 for task in tasks)
    return {
        'has_legs': bool(legs),
        'planned': requested or len(stations),
        'arrived': len(stations) - len(failed),
        'failed_places': [_place(leg.get('to')) for leg in failed],
        'failed_details': [
            (_place(leg.get('to')), ' '.join(leg['error'].split())[:240])
            for leg in failed if isinstance(leg.get('error'), str) and leg['error'].strip()
        ],
        'returned': 'YES' in home_results,
        'home_ok': bool(home_results) and all(value == 'YES' for value in home_results),
        'home_failed': 'FAILED' in home_results,
    }


def _observation(documents):
    tasks = _rows(_object(documents.get('vision_summary.json')).get('tasks'))
    attempted = sum(_int(task.get('attempted_windows')) or 0 for task in tasks)
    completed = sum(_int(task.get('completed_windows')) or 0 for task in tasks)
    known = bool(tasks) and all(_int(task.get('attempted_windows')) is not None
                                and _int(task.get('completed_windows')) is not None
                                for task in tasks)
    return {'known': known, 'attempted': attempted, 'completed': completed,
            'complete': known and attempted > 0 and completed == attempted}


def _evidence(documents):
    index = _object(documents.get('evidence_index.json'))
    manifest = _object(documents.get('manifest.json'))
    mission = _object(documents.get('mission_summary.json'))
    sources = _rows(index.get('sources'))
    tasks = _rows(mission.get('tasks'))
    inventory_tasks = _rows(_object(documents.get('inventory_result.json')).get('tasks'))
    vision = _object(documents.get('vision_summary.json'))
    safety = _object(documents.get('safety_summary.json'))

    def found(suffix):
        return any(row.get('exists') is True and str(row.get('path') or '').endswith(suffix)
                   for row in sources)

    present = [name for name, ok in (
        ('运行概况', True),
        ('任务结果记录', bool(tasks)),
        ('任务总结记录', any(_object(task.get('manager')).get('state') for task in tasks)),
        ('任务过程记录', any(_rows(task.get('manager_tail')) for task in tasks)),
        ('任务结束记录', any(row.get('mission_end') for row in
                          [_object(task.get('assessment')) for task in tasks])),
        ('导航路线记录', any(row.get('recorded_legs') for row in
                          _rows(_object(documents.get('navigation_summary.json')).get('tasks')))),
        ('货位检查记录', any(task.get('state') == 'PRESENT' for task in inventory_tasks)),
        ('视觉记录', bool(_object(vision.get('vision_records')).get('exists'))),
        ('停稳检查记录', _object(safety.get('standstill')).get('status')
         in ('CONFIRMED', 'FAILED')),
        ('收尾记录', bool(mission.get('cleanup_present'))),
        ('巡检状态记录', mission.get('run_state') is not None
         or found('control/patrol_status.json')),
        ('运行遥测记录', found('telemetry/latest.json')),
        ('位置测量记录', found('gt.jsonl')),
    ) if ok]
    missing = _missing_items(manifest)
    present = [name for name in present if name not in missing]
    return present, missing


def _missing_items(manifest):
    missing = []
    for item in _rows(manifest.get('missing')):
        area = item.get('area')
        text = MISSING_TEXT.get(area)
        if text is None:
            text = '部分记录'
        if text not in missing:
            missing.append(text)
    return missing


MISSING_PREFIXES = ('cleanup:', 'standstill:', 'mission_end:', 'inventory:',
                    'observation:', 'navigation_legs:', 'engine_summary:',
                    'task_report:', 'mission:', 'no leg_*.json',
                    'no MISSION_END', 'mission end unverified',
                    'return_home is set', 'observation window counters',
                    'manager summary missing', 'inventory missing',
                    'no control/cancel_result.json', 'STOP proof', 'STOP phase',
                    'only ', 'requested ')


def _failure_texts(manifest):
    """Translate machine failure reasons into short plain sentences.

    Reasons that describe absent records are reported under the evidence section
    instead, so a missing record is never phrased as a proven failure.
    """
    texts = []
    for reason in _list(manifest.get('status_reasons')):
        if reason.startswith(MISSING_PREFIXES):
            continue
        if reason.startswith('navigation evidence shows failed') and not texts:
            # Per-place details are added from the leg records further below.
            texts.append('有检查点没有成功到达')
            continue
        text = None
        for key, value in FAILURE_TEXT.items():
            if reason.startswith(key):
                text = value
                break
        if text is None:
            if reason.startswith('navigation'):
                text = '导航记录显示有检查点没有成功到达'
            elif reason.startswith('STOP') or reason.startswith('robot moved'):
                text = '停止检查没有通过'
            elif reason.startswith('cleanup') or reason.startswith('run close-out'):
                text = '收尾记录显示失败或仍有进程残留'
            elif reason.startswith('MISSION_END'):
                text = '任务结束记录显示失败'
            elif reason.startswith('task claims'):
                text = '任务记录与实际过程记录不一致'
            else:
                text = '记录显示本次巡检没有顺利完成'
        if text not in texts:
            texts.append(text)
    return texts


def assess(documents):
    manifest = _object(documents.get('manifest.json'))
    mission = _object(documents.get('mission_summary.json'))
    safety = _object(documents.get('safety_summary.json'))
    inventory_tasks = _rows(_object(documents.get('inventory_result.json')).get('tasks'))
    verdict = manifest.get('status')
    navigation = _navigation(documents)
    observation = _observation(documents)
    slots = _slots_counts(inventory_tasks)
    standstill = _object(safety.get('standstill'))
    quiet = _object(_object(safety.get('stop')).get('quiet'))
    present, missing = _evidence(documents)
    failures = _failure_texts(manifest)
    for task in inventory_tasks:
        for row in _rows(task.get('verification_anomalies')):
            slot = str(row.get('slot_id') or '')
            rack, separator, suffix = slot.partition('-')
            rack = {'A1': 'A', 'A2': 'B', 'B2': 'C', 'B1': 'D'}.get(rack, rack)
            note = f'{rack}{separator}{suffix} {row.get("label")}'
            if note not in failures:
                failures.append(note)
    source = str(manifest.get('source') or 'LIVE').upper()
    generated = _beijing(manifest.get('generated_at'))
    return {
        'verdict': verdict,
        'headline': VERDICT_TITLE.get(verdict, '无法确认本次巡检结果'),
        'result_lines': _result_lines(verdict, navigation, observation, failures, missing),
        'home_text': _home_text(navigation),
        'standstill_text': _standstill_text(standstill, quiet),
        'slots_text': _slots_text(slots),
        'navigation_text': _navigation_text(navigation),
        'observation_text': _observation_text(observation),
        'anomaly_text': _anomaly_text(verdict, navigation, observation, failures, missing),
        'evidence_present_text': ('本次整理保存了：' + '、'.join(present) + '。')
        if present else '本次没有找到可整理的材料。',
        'evidence_missing_text': ('缺失：' + '、'.join(missing) + '。')
        if missing else '缺失：无。',
        'generated_at': _stamp(generated),
        'source': source,
        'offline': source != 'LIVE',
        'manifest_status': verdict,
        'run_id': manifest.get('run_id'),
        'run_dir': manifest.get('run_dir'),
        'navigation': navigation,
        'observation': observation,
        'slots': slots,
        'standstill': standstill,
        'failures': failures,
        'missing': missing,
        'present': present,
    }


def _result_lines(verdict, navigation, observation, failures, missing):
    lines = []
    if verdict == 'COMPLETE':
        planned = navigation['planned']
        lines.append(f'机器人按计划完成了全部 {planned} 个检查点的检查。'
                     if planned else '机器人完成了本次巡检。')
    elif verdict == 'PARTIAL':
        if navigation['has_legs'] and navigation['arrived'] < navigation['planned']:
            lines.append(f'计划检查 {navigation["planned"]} 个检查点，'
                         f'其中 {navigation["arrived"]} 个成功到达。')
        if observation['known'] and not observation['complete']:
            lines.append(f'{observation["attempted"]} 次观察拍摄完成了 {observation["completed"]} 次。')
        lines.append('检查没有全部完成，机器人随后返回了出发点。')
    elif verdict == 'FAILED':
        lines.append('这次巡检没有顺利完成。')
        for text in failures[:2]:
            lines.append(text + '。')
    elif verdict == 'INCOMPLETE_RECORDS':
        lines.append('现有记录不足以确认巡检是否完整完成。')
        if missing:
            lines.append('缺少的材料包括：' + '、'.join(missing[:4]) + '。')
    else:
        lines.append('没有足够的记录判断这次巡检的结果。')
    return lines


def _home_text(navigation):
    if navigation['home_ok']:
        return '机器人已返回出发点。'
    if navigation['home_failed']:
        return '机器人没有成功返回出发点。'
    if navigation['returned']:
        return '返航记录不完整，无法确认机器人是否回到出发点。'
    return '没有找到返航记录，无法确认机器人是否回到出发点。'


def _standstill_text(standstill, quiet):
    status = standstill.get('status')
    if status == 'CONFIRMED':
        return (f'停止后观察了约 {_seconds(quiet.get("window_s"))} 秒，'
                '位置没有明显移动，可以确认机器人已停稳。')
    if status == 'FAILED':
        return '停止检查没有通过，不能确认机器人已经停稳。'
    if status == 'MISSING':
        return '缺少停稳检查记录，无法确认机器人是否已经停稳。'
    return '没有找到停稳检查记录，无法确认机器人是否已经停稳。'


def _slots_text(slots):
    if not slots['total']:
        return '没有货位检查记录，无法确认货位和货物情况。'
    text = (f'共检查 {slots["total"]} 个货位，其中 {slots["occupied"]} 个有货物，'
            f'{slots["empty"]} 个空置')
    if slots['unknown']:
        text += f'，{slots["unknown"]} 个未能确认'
    else:
        text += '，没有未能确认的货位'
    return text + '。'


def _navigation_text(navigation):
    if not navigation['has_legs']:
        return '没有导航路线记录，无法确认机器人到过哪些检查点。'
    planned, arrived = navigation['planned'], navigation['arrived']
    failed = [place for place in navigation['failed_places'] if place != '出发点']
    if failed or arrived < planned:
        text = f'计划检查 {planned} 个检查点，{arrived} 个到达'
        if failed:
            text += '，' + '、'.join(failed) + '没有成功到达'
        else:
            text += '，其余检查点没有留下导航记录'
    else:
        text = f'计划检查 {planned} 个检查点，全部成功到达'
    details = navigation.get('failed_details', [])
    if details:
        text += '（' + '；'.join(f'{place}：{reason}' for place, reason in details) + '）'
    if navigation['home_ok']:
        text += '；返程也已成功到达出发点'
    elif navigation['home_failed']:
        text += '；返程没有成功回到出发点'
    return text + '。'


def _observation_text(observation):
    if not observation['known']:
        return '没有观察拍摄记录，无法确认检查点是否完成拍摄。'
    if observation['attempted'] == 0:
        return '没有进行观察拍摄。'
    if observation['complete']:
        return (f'{observation["attempted"]} 次观察拍摄都完成了。'
                if observation['attempted'] > 1 else '观察拍摄已完成。')
    return f'共进行 {observation["attempted"]} 次观察拍摄，完成了 {observation["completed"]} 次。'


def _anomaly_text(verdict, navigation, observation, failures, missing):
    parts = list(failures)
    if verdict == 'PARTIAL':
        if navigation['arrived'] < navigation['planned']:
            parts.append(f'计划检查的 {navigation["planned"]} 个检查点中，'
                         f'有 {navigation["planned"] - navigation["arrived"]} 个没有完成')
        if observation['known'] and not observation['complete']:
            parts.append('部分观察拍摄没有完成')
        if not parts:
            parts.append('任务提前结束，检查没有全部完成')
    home = _navigation_anomaly(navigation)
    if home and home not in parts:
        parts.append(home)
    if missing:
        parts.append('记录不完整：' + '、'.join(missing))
    if not parts:
        return '本次记录中没有发现异常。'
    return '；'.join(parts) + '。'


def _navigation_anomaly(navigation):
    """A failed return leg is an anomaly even when every checkpoint arrived."""
    if navigation['home_failed']:
        return '返程没有成功回到出发点'
    return None


def render_main(documents):
    result = assess(documents)
    lines = ['# 巡检报告', '']
    meta = []
    if result['run_id']:
        meta.append(f'运行编号：`{result["run_id"]}`')
    if result['generated_at']:
        meta.append(f'报告整理时间：{result["generated_at"]}')
    meta.append('本报告只反映这一次巡检，不代表机器人当前状态。')
    if result['offline']:
        meta.append('说明：这是离线构造的示例，不是真实机器人运行结果。')
    lines += [f'> {line}' for line in meta]
    lines += ['', '## 一、巡检结果', '', f'**{result["headline"]}。**']
    lines += ['']
    lines += [line for line in result['result_lines']]
    mission = _object(documents.get('mission_summary.json'))
    task_errors = _rows(mission.get('task_errors'))
    if task_errors:
        lines += ['', '**任务失败记录**', '']
        lines += [f'- {row["reason"]}' for row in task_errors]
    cleanup = _object(mission.get('cleanup'))
    if result['verdict'] == 'FAILED':
        for field in ('failure', 'stop_error'):
            reason = cleanup.get(field)
            if isinstance(reason, str) and reason.strip():
                lines += ['', f'启动或收尾记录：{reason.strip()}']
    preview_failures = _rows(mission.get('preview_failures'))
    if preview_failures:
        lines += ['', '**路线预览失败记录**', '',
                  '以下预览未发出运动指令。']
        lines += ['', *[f'- {row["reason"]}' for row in preview_failures]]
    cleanup_status = {'CONFIRMED': '本轮仿真进程已收栈。',
                      'FAILED': '收栈记录显示异常。'}.get(
                          mission.get('cleanup_status'), '缺少完整回执，无法确认收栈。')
    lines += ['', '**HOME 到达** ' + result['home_text'],
              '', '**物理停稳** ' + result['standstill_text'],
              '', '**系统收栈** ' + cleanup_status]
    navigation_tasks = {task.get('task_id'): task for task in
                        _rows(_object(documents.get('navigation_summary.json')).get('tasks'))}
    for index, task in enumerate(_rows(mission.get('tasks')), 1):
        assessment = _object(task.get('assessment'))
        verdict = assessment.get('verdict')
        label = {'COMPLETE': '完成', 'PARTIAL': '部分完成', 'FAILED': '失败',
                 'INCOMPLETE_RECORDS': '记录不完整'}.get(verdict, '待确认')
        lines += ['', f'### 任务 {index} · {label}', '']
        lines.append(f'- 任务编号：`{_cell(task.get("task_id"))}`')
        home = {'YES': '已到达', 'FAILED': '返航失败'}.get(assessment.get('home'), '待确认')
        manager_home = _object(_object(task.get('manager')).get('home_leg'))
        attempts = manager_home.get('attempts')
        suffix = f'（尝试 {attempts} 轮）' if type(attempts) is int else ''
        lines.append(f'- HOME {home}{suffix}')
        legs = _rows(navigation_tasks.get(task.get('task_id'), {}).get('legs'))
        final = {str(leg.get('to')): leg for leg in legs if leg.get('to')}
        windows = {row.get('station'): row for row in _rows(task.get('observation_windows'))}
        events = _rows(task.get('runtime_events'))
        skipped = {row.get('station'): row for row in events if row['event'] == 'STATION_SKIPPED'}
        for station in dict.fromkeys([*final, *windows, *skipped]):
            if not station or station.upper() in {'HOME', 'HOME_APPROACH'}:
                continue
            leg, window = final.get(station, {}), windows.get(station, {})
            if station in skipped:
                outcome, reason = '已跳过', skipped[station].get('reason')
            elif window.get('ok') is True:
                outcome, reason = '观察完成', None
            elif window:
                outcome, reason = '观察未完成', window.get('reason') or window.get('error')
            elif leg and not _leg_ok(leg):
                outcome, reason = '到站失败', leg.get('error')
            else:
                outcome, reason = '已到站，观察明细缺失', None
            lines.append(f'  - {_place(station)} {outcome}' + (f'（{_cell(NAV_REASONS.get(str(reason), reason))}）' if reason else ''))
        for event in events:
            if event['event'] == 'NAV_RECOVERY':
                reason = event.get('reason') or event.get('result')
                attempt = event.get('attempt')
                strategy = NAV_STRATEGIES.get(str(event.get('strategy')))
                lines.append(f'- 导航恢复 {_place(event.get("station"))}'
                             + (f'，第 {attempt} 次尝试' if attempt is not None else '')
                             + (f'，{strategy}' if strategy else '')
                             + (f'（{_cell(NAV_REASONS.get(str(reason), reason))}）' if reason else ''))
            elif event['event'] == 'HOME_RESULT' and event.get('reason'):
                reason = event['reason']
                lines.append(f'- 返航记录 {_cell(NAV_REASONS.get(str(reason), reason))}')
        if not any(row['event'] == 'NAV_RECOVERY' for row in events):
            attempts = [leg.get('to') for leg in legs if leg.get('to')]
            retries = len(attempts) - len(set(attempts))
            if retries:
                lines.append(f'- 航段记录包含 {retries} 次重复尝试。')
    lines += ['', '## 二、检查情况', '',
              f'**货位和货物：** {result["slots_text"]}', '',
              f'**导航和到站：** {result["navigation_text"]}', '',
              f'**观察拍摄：** {result["observation_text"]}', '',
              f'**异常情况：** {result["anomaly_text"]}']
    inv_tasks = _rows(_object(documents.get('inventory_result.json')).get('tasks'))
    if inv_tasks:
        merged_slots = {}
        for inv_task in inv_tasks:
            for slot in _rows(inv_task.get('slots')):
                sid = slot.get('slot_id')
                if not sid:
                    continue
                prev = merged_slots.get(sid)
                if prev is None or slot.get('state') in ('OCCUPIED', 'EMPTY'):
                    merged_slots[sid] = slot
        identities = sorted({s['object_id'] for s in merged_slots.values() if s.get('object_id')})
        if identities:
            lines += ['', f'**已识别货物身份（{len(identities)} 个）：** ' + '、'.join(identities)]
        if merged_slots:
            slot_table = [
                [sid, SLOT_TEXT.get(s.get('state'), s.get('state') or '未知'),
                 s.get('object_id') or '-', s.get('marker_id') if s.get('marker_id') is not None else '-',
                 s.get('unknown_reason') or '-']
                for sid, s in sorted(merged_slots.items())
            ]
            lines += ['', '### 货位识别明细', '']
            lines += _table(['货位', '状态', '货物身份', '标记 ID', '未确认原因'], slot_table)
    dyn_obs = _object(documents.get('navigation_summary.json')).get('dynamic_obstacle')
    if isinstance(dyn_obs, dict) and dyn_obs.get('entity'):
        lines += ['', '### 动态障碍闭环', '']
        lines.append(f'- 实体：`{_cell(dyn_obs.get("entity"))}`，地图位置：`{_cell(dyn_obs.get("pose_map"))}`，Gazebo 世界坐标：`{_cell(dyn_obs.get("pose_world"))}`')
        lines.append(f'- Gazebo 实体确认：`{"已确认" if dyn_obs.get("pose_confirmed") else "未确认"}`；移除确认：`{"已确认删除" if dyn_obs.get("verified_absent") else "未确认/未移除"}`')
        lines.append(f'- LiDAR 感知：`{"已确认" if dyn_obs.get("lidar_confirmed") else "未确认"}`（`scan_sequence={_cell(dyn_obs.get("scan_sequence"))}`）')
        lines.append(f'- Costmap 更新：放置前 `{_cell(dyn_obs.get("costmap_before"))}` → 放置后 `{_cell(dyn_obs.get("lethal_cells"))}` 致命格（`seq={_cell(dyn_obs.get("costmap_sequence"))}`）→ 移除后清除：`{"已恢复" if dyn_obs.get("costmap_cleared") else "未确认"}`（剩余致命格 `{_cell(dyn_obs.get("lethal_cells_after_remove"))}`，`seq={_cell(dyn_obs.get("costmap_cleared_sequence"))}`）')
        detour = _object(dyn_obs.get('detour'))
        if detour:
            lines.append(f'- Nav2 重规划：状态 `{_cell(detour.get("phase"))}`，原路径 `{_cell(detour.get("old_leg"))}`（`{_cell(detour.get("old_path_length_m"))} m`）→ 绕行路径 `{_cell(detour.get("new_leg"))}`（`{_cell(detour.get("new_path_length_m"))} m`）')
            lines.append(f'- 机器人实际绕行轨迹：实走 `{_cell(detour.get("trajectory_length_m"))} m`，距障碍最小净距 `{_cell(detour.get("min_dist_to_obs_m"))} m`')
    rechecks = _rows(mission.get('rechecks'))
    if rechecks:
        lines += ['', '### 中文智能补检', '']
        for idx, rec in enumerate(rechecks, 1):
            lines.append(f'- **补检 {idx}**：来源任务 `{_cell(rec.get("source_task_id"))}` → 补检任务 `{_cell(rec.get("task_id"))}`（`preview_id={_cell(rec.get("preview_id"))}`，终态 `{_cell(rec.get("terminal_state"))}`）')
            if rec.get('text'):
                lines.append(f'  - 原始中文指令：{rec["text"]}')
            lines.append(f'  - 请求数量：`{_cell(rec.get("requested_count"))}`，目标货位：`{", ".join(rec.get("planned_slots") or []) or "无"}`')
            skipped = _rows(rec.get('skipped_slots'))
            if skipped:
                skip_desc = '；'.join(f'{s.get("slot_id")}（{s.get("skip_reason")}）' for s in skipped)
                lines.append(f'  - 已跳过货位：{skip_desc}')
            observed = _rows(rec.get('observed_results'))
            if observed:
                obs_desc = '；'.join(
                    f'{o.get("slot_id")}={SLOT_TEXT.get(o.get("state"), o.get("state"))}'
                    + (f'({o.get("object_id")})' if o.get('object_id') else '')
                    for o in observed
                )
                lines.append(f'  - 补检后货位状态：{obs_desc}')
    lines += ['', '## 三、证据记录', '', result['evidence_present_text'], '',
              result['evidence_missing_text'], '',
              '原始记录保存在原运行目录，本次整理只读取、没有改动。', '',
              '这些记录来自该次运行；如果机器人之后又运行过，当前状态请以新的记录为准。', '',
              '详细字段、文件清单和校验值见同目录的技术详情附件。']
    photos = _rows(_object(documents.get('vision_summary.json')).get('report_photos'))
    lines += ['', '**巡检照片**', '']
    if photos:
        lines += ['以下照片来自本次运行的观察记录，每个观察过程展示一张。', '']
        task_numbers = {task.get('task_id'): index
                        for index, task in enumerate(_rows(mission.get('tasks')), 1)}
        for photo in photos:
            station = _place(photo.get('observation'))
            task_number = task_numbers.get(photo.get('task_id'))
            title = f'任务 {task_number} · {station}' if task_number is not None else station
            lines += [f'**{title}**', '', f'![{title}]({photo.get("path")})', '']
    else:
        lines += ['未找到可展示的本次巡检照片。', '']
    return '\n'.join(lines).rstrip() + '\n'


def render_technical(documents):
    result = assess(documents)
    manifest = _object(documents.get('manifest.json'))
    mission = _object(documents.get('mission_summary.json'))
    navigation = _object(documents.get('navigation_summary.json'))
    inventory = _object(documents.get('inventory_result.json'))
    vision = _object(documents.get('vision_summary.json'))
    safety = _object(documents.get('safety_summary.json'))
    index = _object(documents.get('evidence_index.json'))

    task_rows = []
    for task in _rows(mission.get('tasks')):
        manager = _object(task.get('manager'))
        home = _object(manager.get('home_leg'))
        assessment = _object(task.get('assessment'))
        task_rows.append([task.get('task_id'), task.get('mode'), task.get('state'),
                          task.get('return_home'), manager.get('state'),
                          manager.get('reason'), manager.get('completed'),
                          manager.get('failed'), home.get('ok'), home.get('attempts'),
                          assessment.get('verdict'), assessment.get('home')])
    event_rows = [[task.get('task_id'), row.get('event'), row.get('state'), row.get('reason')]
                  for task in _rows(mission.get('tasks'))
                  for row in _rows(task.get('manager_tail'))]
    leg_rows = [[task.get('task_id'), leg.get('file'), leg.get('to'), leg.get('ok'),
                 leg.get('action_terminal_status'), leg.get('action_accepted'),
                 leg.get('already_at_station'), leg.get('via_home')]
                for task in _rows(navigation.get('tasks'))
                for leg in _rows(task.get('legs'))]
    vision_rows = [[task.get('task_id'), task.get('attempted_windows'),
                    task.get('completed_windows'), task.get('coverage'),
                    task.get('confidence')]
                   for task in _rows(vision.get('tasks'))]
    inventory_rows = [[task.get('task_id'), task.get('state'), task.get('source'),
                       task.get('recognition_method'), task.get('confidence'),
                       task.get('coverage'), task.get('states')]
                      for task in _rows(inventory.get('tasks'))]
    slot_rows = [[task.get('task_id'), slot.get('slot_id'), slot.get('state'),
                  slot.get('object_id'), slot.get('marker_id'), slot.get('unknown_reason'),
                  slot.get('observation_source')]
                 for task in _rows(inventory.get('tasks'))
                 for slot in _rows(task.get('slots'))]
    source_rows = [[row.get('path'), row.get('exists'), row.get('bytes'),
                    row.get('sha256') if row.get('sha256') else '未计算或读取失败']
                   for row in _rows(index.get('sources'))]
    stop = _object(safety.get('stop'))
    quiet = _object(stop.get('quiet'))
    standstill = _object(safety.get('standstill'))
    preflight = _object(safety.get('preflight'))
    teardown = _object(safety.get('teardown'))

    lines = [
        '# 技术详情（附件）', '',
        '> 本附件保留技术字段、状态代码和校验信息，供开发和审查追溯；主报告不展示这些内容。',
        '',
        '## 1. 基本信息', '',
    ]
    lines += _table(['字段', '值'], [
        ['运行编号', result['run_id']],
        ['证据来源', result['source']],
        ['采集器状态', manifest.get('status')],
        ['采集器判定原因', manifest.get('status_reasons')],
        ['采集器缺失项', manifest.get('missing')],
        ['整理时间', manifest.get('generated_at')],
        ['任务数', len(_rows(mission.get('tasks')))],
        ['运行目录', result['run_dir']],
        ['收尾范围', teardown.get('scope')],
        ['整机收栈声明', teardown.get('system_wide_claim')],
    ])
    lines += ['', '## 2. 任务与返航', '']
    lines += _table(['task_id', 'mode', 'report state', 'return_home', 'manager state',
                     'manager reason', 'completed', 'failed', 'home ok', 'home attempts',
                     '采集器任务判定', '返航判定'], task_rows)
    lines += ['', '### 经理事件尾部', '']
    lines += _table(['task_id', 'event', 'state', 'reason'], event_rows)
    lines += ['', '## 3. 导航航段', '']
    lines += _table(['task_id', 'file', 'to', 'ok', 'terminal_status', 'accepted',
                     'already_at_station', 'via_home'], leg_rows)
    lines += ['', '说明：`terminal_status = 4` 表示 Nav2 Action SUCCEEDED，只说明动作成功，'
                  '不是定位或巡检精度证明；同一站点以最后一次尝试为准。', '']
    lines += ['## 4. 视觉与观察', '']
    lines += _table(['task_id', 'attempted_windows', 'completed_windows', 'coverage',
                     'confidence'], vision_rows)
    lines += ['', f'- vision/records.jsonl: {_cell(vision.get("vision_records"))}', '',
              '说明：`UNKNOWN / NOT_DETECTED` 不算识别成功；`confidence = null` 表示 ArUco 不提供概率。', '']
    lines += ['## 5. 库存明细', '']
    lines += _table(['task_id', 'state', 'source', 'recognition_method', 'confidence',
                     'coverage', 'states'], inventory_rows)
    lines += ['']
    lines += _table(['task_id', 'slot_id', 'state', 'object_id', 'marker_id',
                     'unknown_reason', 'observation_source'], slot_rows)
    lines += ['', '说明：本表保留原始货位状态；主报告只汇总“有货物 / 空置 / 未能确认”。', '']
    lines += ['## 6. 停止与收尾检查', '']
    lines += _table(['字段', '值'], [
        ['standstill.status', standstill.get('status')],
        ['standstill.reason', standstill.get('reason')],
        ['stop.phase', stop.get('phase')],
        ['stop.ok', stop.get('ok')],
        ['stop.error', stop.get('error')],
        ['stop.quiet.window_s', quiet.get('window_s')],
        ['stop.quiet.gt_max_displacement_m', quiet.get('gt_max_displacement_m')],
        ['stop.quiet.gt_final_displacement_m', quiet.get('gt_final_displacement_m')],
        ['stop.quiet.gt_max_yaw_delta_rad', quiet.get('gt_max_yaw_delta_rad')],
        ['stop.quiet.odom_samples', quiet.get('odom_samples')],
        ['stop.quiet.gt_samples', quiet.get('gt_samples')],
        ['stop.active_before', stop.get('active_before')],
        ['stop.remaining_active', stop.get('remaining_active')],
        ['stop.cmd_vel_publishers', stop.get('cmd_vel_publishers')],
        ['stop.issues', stop.get('issues')],
        ['cleanup.run_id', (mission.get('cleanup') or {}).get('run_id')],
        ['cleanup.failure', (mission.get('cleanup') or {}).get('failure')],
        ['cleanup.stop_error', (mission.get('cleanup') or {}).get('stop_error')],
        ['cleanup.remaining_token_pids', (mission.get('cleanup') or {}).get('remaining_token_pids')],
        ['preflight.present', preflight.get('present')],
        ['preflight.ok', preflight.get('ok')],
        ['preflight.failed', preflight.get('failed')],
        ['preflight.costmap_unfrozen', preflight.get('costmap_unfrozen')],
        ['collision_monitor', safety.get('collision_monitor')],
    ])
    lines += ['', '说明：只有 `standstill.status = CONFIRMED` 才支持“已停稳”；停止指令本身不等于物理停稳。'
                  '收尾只覆盖本 run token 的进程清单，不代表整机或整个 ROS 图已空。', '']
    lines += ['## 7. 证据文件与校验', '']
    lines += _table(['path', 'exists', 'bytes', 'sha256'], source_rows)
    lines += ['', '说明：超过 2 MiB 的文件不计算摘要，只保留路径和大小。', '']
    lines += ['## 8. 判定口径与限制', '', f'- 采集器状态：`{manifest.get("status")}`']
    lines += [f'- 采集器依据：{item}' for item in _list(manifest.get('basis'))]
    lines += [f'- 采集器限制：{item}' for item in _list(manifest.get('limits'))]
    lines += [
        '- 主报告不展示运行编号、任务编号、状态代码、货位编号和技术字段。',
        '- 离线示例会明确标注“不是真实机器人运行结果”，不能作为实机测试证据。',
        '',
    ]
    return '\n'.join(lines).rstrip() + '\n'


def render_documents(documents):
    return {
        MAIN_REPORT: render_main(documents),
        TECHNICAL_REPORT: render_technical(documents),
    }


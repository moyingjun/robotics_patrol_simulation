#!/usr/bin/env python3
"""Bounded task plans; no ROS imports, model calls or motion side effects."""
import hashlib
import json
import math
import re
from datetime import datetime
from pathlib import Path
from uuid import uuid4
from zoneinfo import ZoneInfo

ROOT = Path(__file__).resolve().parent.parent
MAX_STEPS = 8
LABELS = {
    'inspection_a': 'A 点', 'inspection_b': 'B 点',
    'inspection_c': 'C 点', 'inspection_return': '固定起点',
}
ALIASES = {'a': 'inspection_a', 'b': 'inspection_b', 'c': 'inspection_c',
           'return': 'inspection_return', 'home': 'inspection_return',
           '返回': 'inspection_return', '1': 'inspection_a',
           '2': 'inspection_b', '3': 'inspection_c', '4': 'inspection_return'}


class PlanError(ValueError):
    pass


def timestamp():
    return datetime.now(ZoneInfo('Asia/Shanghai')).isoformat(timespec='milliseconds')


def digest(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def load_registry(root=ROOT):
    # These are the existing, tested points. Never accept coordinates from UI/AI.
    import yaml
    root = Path(root)
    config_path = root / 'config/waypoints.json'
    config = json.loads(config_path.read_text(encoding='utf-8'))
    if config.get('frame') != 'map':
        raise PlanError('地点表坐标系必须为 map')
    points = {}
    for item in config['patrol']:
        name = item['name']
        if name in points or name not in LABELS:
            raise PlanError('重复或不支持的地点 ID: ' + name)
        if not all(isinstance(item.get(k), (int, float))
                   and not isinstance(item[k], bool) and math.isfinite(item[k])
                   for k in ('x', 'y', 'yaw')):
            raise PlanError('地点包含无效坐标: ' + name)
        points[name] = {k: float(item[k]) for k in ('x', 'y', 'yaw')}
    if not points:
        raise PlanError('地点表为空')
    map_relative = config.get('map_yaml', 'maps/indoor.yaml')
    map_path = root / map_relative
    metadata = yaml.safe_load(map_path.read_text(encoding='utf-8'))
    image_path = map_path.parent / metadata['image']
    return {'root': root, 'points': points, 'frame': 'map',
            'map_path': map_path.resolve(),
            'labels': {p['name']: p.get('label', LABELS[p['name']]) for p in config['patrol']},
            'map': {'yaml': map_relative, 'yaml_sha256': digest(map_path),
                    'image_sha256': digest(image_path)},
            'waypoints_sha256': digest(config_path)}


def build_plan(selections, registry):
    if not selections or len(selections) > MAX_STEPS:
        raise PlanError(f'请选择 1 到 {MAX_STEPS} 个地点')
    steps = []
    for i, selection in enumerate(selections, 1):
        key = str(selection).strip().lower()
        destination = ALIASES.get(key, key)
        if destination not in registry['points']:
            raise PlanError('未知地点，整份任务已拒绝: ' + str(selection))
        steps.append({'step_id': i, 'action': 'navigate', 'destination': destination})
    plan = {'schema_version': 1, 'plan_id': uuid4().hex,
            'created_at': timestamp(), 'frame': 'map',
            'map': registry['map'].copy(),
            'waypoints_sha256': registry['waypoints_sha256'], 'steps': steps}
    validate_plan(plan, registry)
    return plan


def validate_plan(plan, registry):
    expected = {'schema_version', 'plan_id', 'created_at', 'frame', 'map',
                'waypoints_sha256', 'steps'}
    if not isinstance(plan, dict) or set(plan) != expected:
        raise PlanError('任务字段不符合协议')
    if type(plan['schema_version']) is not int or plan['schema_version'] != 1:
        raise PlanError('不支持的任务版本')
    if not isinstance(plan['plan_id'], str) or not re.fullmatch('[0-9a-f]{32}', plan['plan_id']):
        raise PlanError('任务 ID 必须为生成器提供的 UUID')
    if not isinstance(plan['created_at'], str):
        raise PlanError('无效的任务时间')
    try:
        if datetime.fromisoformat(plan['created_at']).tzinfo is None:
            raise ValueError('missing timezone')
    except ValueError as exc:
        raise PlanError('任务时间必须为含时区的 ISO 格式') from exc
    if plan['frame'] != 'map' or plan['map'] != registry['map']:
        raise PlanError('地图版本或坐标系不匹配，请重新生成计划')
    if plan['waypoints_sha256'] != registry['waypoints_sha256']:
        raise PlanError('地点表已经变化，请重新生成计划')
    steps = plan['steps']
    if not isinstance(steps, list) or not 1 <= len(steps) <= MAX_STEPS:
        raise PlanError('任务步骤数量无效')
    for i, step in enumerate(steps, 1):
        if not isinstance(step, dict) or set(step) != {'step_id', 'action', 'destination'}:
            raise PlanError('步骤字段无效；不允许外部坐标或命令')
        if type(step['step_id']) is not int or step['step_id'] != i:
            raise PlanError('步骤序号必须连续')
        if step['action'] != 'navigate' or not isinstance(step['destination'], str) or step['destination'] not in registry['points']:
            raise PlanError('动作或地点不在白名单')
    return plan


def execute_steps(plan, registry, navigate, emit):
    """Run already bounded goals in order; a failure stops the remaining steps."""
    validate_plan(plan, registry)  # Validate ALL steps before the first goal.
    results = []
    for step in plan['steps']:
        emit('step_started', step=step)
        navigation = navigate(registry['points'][step['destination']], step)
        success = navigation.get('success') is True
        canceled = navigation.get('cancellation', {}).get('canceled_confirmed') is True
        entry = {**step, 'status': 'succeeded' if success else 'canceled' if canceled else 'failed',
                 'navigation': navigation}
        results.append(entry)
        emit('step_finished', result=entry)
        if not success:
            break
    return {'outcome': 'succeeded' if len(results) == len(plan['steps'])
            and all(x['status'] == 'succeeded' for x in results)
            else 'canceled' if results and results[-1]['status'] == 'canceled' else 'failed',
            'steps': results, 'completed_steps': sum(x['status'] == 'succeeded' for x in results),
            'skipped_steps': len(plan['steps']) - len(results)}

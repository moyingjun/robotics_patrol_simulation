#!/usr/bin/env python3
"""Dependency-free client for local, bounded warehouse decisions. No ROS motion."""
import json
import math
import time
import urllib.parse
import urllib.request

OPTIONS = ('continue', 'hold_review', 'retry_observation')
PROMPT_VERSION = 'warehouse_disposition_zh_v2_comparison_facts'


def comparison_facts(observation):
    # Exact string comparison is code's job. These are factual relations, not
    # a model verdict or a permission to move. Raw observations remain in logs.
    def relation(actual, expected):
        if actual is None or actual in ('', 'unknown'):
            return '未读出'
        return '符合台账' if actual == expected else '不符合台账'
    facts = {'身份核对': relation(observation.get('qr'), observation.get('expected_qr')),
            '颜色核对': relation(observation.get('observed_color'), observation.get('expected_color')),
            '画面': {'blurred': '模糊', 'clear': '清楚', 'unreadable':'不可读'}.get(observation.get('image_quality'), '未说明'),
            '标签数量': observation.get('label_count')}
    if observation.get('cabinet_id'):
        facts.update({'检查对象':'2行4列货格，颜色核对指所有货格与台账关系',
            '货柜':observation['cabinet_id'], '观察完整':observation.get('complete'),
            '明确异常货格':observation.get('mismatched_cells',[]),
            '未知货格':observation.get('unknown_cells',[]),
            '实际计数':observation.get('counts',{}), '台账计数':observation.get('expected_counts',{})})
    return facts


def build_request(observation, model='multilingual'):
    facts = comparison_facts(observation)
    return {'model': model, 'state': facts, 'questions': {'disposition': {
        'type': 'choice',
        'instructions': '请选择仓库巡检处置。身份或颜色不符合台账时人工复核；未读出或画面模糊或多个标签时重新观察；身份颜色均符合且清楚时继续。',
        'criteria': {
            'continue': '身份颜色均符合台账，继续任务。',
            'hold_review': '身份或颜色不符合台账，人工复核。',
            'retry_observation': '身份或颜色未读出，或模糊、多标签，重新观察。'
        }}}}


def validate_response(data):
    if not isinstance(data, dict):
        raise ValueError('Response must be an object')
    answer = data.get('answers', {}).get('disposition', {})
    probabilities = answer.get('probabilities', {})
    if answer.get('type') != 'choice' or answer.get('choice') not in OPTIONS:
        raise ValueError('Invalid decision choice')
    if set(probabilities) != set(OPTIONS):
        raise ValueError('Incomplete decision probabilities')
    for probability in probabilities.values():
        if (isinstance(probability, bool) or not isinstance(probability, (int, float)) or
            not math.isfinite(probability) or not 0 <= probability <= 1):
            raise ValueError('Invalid probability')
    if abs(sum(probabilities.values())-1.) > .001:
        raise ValueError('Probabilities do not sum to one')
    choice = answer['choice']
    if probabilities[choice] + .0002 < max(probabilities.values()):
        raise ValueError('Choice is inconsistent with probabilities')
    if data.get('usage', {}).get('truncated'):
        raise ValueError('Model input was truncated')
    return answer


def request_decision(observation, config):
    base = config.get('base_url', 'http://127.0.0.1:8766')
    url = urllib.parse.urlparse(base)
    if url.scheme != 'http' or url.hostname not in ('127.0.0.1', 'localhost', '::1') or url.username:
        raise ValueError('Local Laya endpoint must use loopback HTTP')
    body = build_request(observation, config.get('model', 'multilingual'))
    request = urllib.request.Request(base.rstrip('/') + '/v1/systemone',
        data=json.dumps(body, ensure_ascii=False).encode(), method='POST',
        headers={'Content-Type': 'application/json'})
    started = time.perf_counter()
    with urllib.request.urlopen(request, timeout=config.get('timeout_seconds', 8)) as response:
        data = json.loads(response.read(200000))
        inference = response.headers.get('X-Inference-Time-Ms')
    elapsed = (time.perf_counter()-started)*1000
    answer = validate_response(data)
    return {'source': 'laya', 'proposed_choice': answer['choice'],
            'answer_probability': answer['probabilities'][answer['choice']],
            'native_confidence': answer.get('confidence'),
            'probabilities': answer['probabilities'], 'model': data.get('model'),
            'routing': data.get('routing'), 'prompt_version': 'warehouse_cabinet_grid_zh_v1_three_choices' if observation.get('cabinet_id') else PROMPT_VERSION,
            'http_wall_ms': round(elapsed, 3), 'server_inference_ms': float(inference) if inference else None,
            'model_request': body, 'model_response': data}

#!/usr/bin/env python3
"""Bounded local Laya / optional Jev adapters, with independent policy gates."""
import json
import math
import os
import time
import urllib.request

OPTIONS = ('continue', 'hold_review', 'retry_observation')


def rule_choice(observation):
    status = observation.get('status')
    if status == 'normal':
        return 'continue'
    if status in ('unreadable', 'ambiguous'):
        return 'retry_observation'
    return 'hold_review'


def payload(observation, model):
    # No camera image, GPS coordinate, secret or free-form robot command is sent.
    facts = {key: observation.get(key) for key in
             ('station', 'qr', 'expected_qr', 'observed_color', 'expected_color', 'status', 'color_ratios')}
    return {'model': model, 'state': facts, 'questions': {'disposition': {
        'type': 'choice',
        'instructions': '根据已核实的巡检观测从固定选项选择处置。身份或颜色不符必须人工复核；不可读应重新观察；完全正常才能继续。',
        'criteria': {'continue': '身份和颜色均符合预期，可以继续下一任务',
                     'hold_review': '身份或颜色不符合，或者存在无法排除的异常，需要人工复核',
                     'retry_observation': '画面不可读或多目标不明确，先重新采样一次'}}}}


def validate_answer(data):
    answer = data.get('answers', {}).get('disposition', {})
    choice, confidence = answer.get('choice'), answer.get('confidence')
    if (answer.get('type') != 'choice' or choice not in OPTIONS or
        isinstance(confidence, bool) or not isinstance(confidence, (float, int)) or
        not math.isfinite(confidence) or not 0 <= confidence <= 1):
        raise ValueError('Invalid Jev choice/confidence')
    return choice, confidence


def decide(observation, config, backend='auto'):
    if backend not in ('auto', 'rules', 'jev', 'laya'):
        raise ValueError('Unknown decision backend')
    minimum = rule_choice(observation)
    output = {'source': 'rules', 'choice': minimum, 'rule_choice': minimum,
              'reason': 'deterministic_policy', 'jev_called': False}
    if backend == 'laya' or (backend == 'auto' and 'base_url' in config):
        from laya_client import request_decision
        try:
            output = request_decision(observation, config)
            output.update(choice=output['proposed_choice'], rule_choice=minimum,
                          reason='laya_suggestion', choice_source='laya')
            if output['answer_probability'] < config.get('minimum_answer_probability', .8):
                output.update(choice='hold_review', reason='uncalibrated_probability_gate', choice_source='policy_gate')
            if minimum == 'hold_review':
                output.update(choice='hold_review', reason='anomaly_policy_gate', choice_source='policy_gate')
            elif minimum == 'retry_observation' and output['choice'] == 'continue':
                output.update(choice='retry_observation', reason='unreadable_policy_gate', choice_source='policy_gate')
            output['automatic_motion_approved'] = False
        except Exception as exc:
            output.update(choice=minimum if backend == 'auto' else 'hold_review',
                          reason='laya_error_' + type(exc).__name__, laya_called=True,
                          automatic_motion_approved=False)
        return output
    key = os.environ.get('TYPESAFE_API_KEY')
    if backend == 'rules':
        return output
    if not key:
        output['reason'] = 'jev_key_missing_rules_fallback'
        if backend == 'jev':
            output.update(choice='hold_review', reason='jev_required_but_key_missing')
        return output
    request_body = payload(observation, config['model'])
    output['jev_request'] = request_body
    started = time.monotonic()
    try:
        request = urllib.request.Request('https://api.typesafe.ai/v1/systemone',
            data=json.dumps(request_body, ensure_ascii=False).encode(), method='POST',
            headers={'Content-Type': 'application/json', 'Authorization': 'Bearer ' + key})
        output['jev_called'] = True
        with urllib.request.urlopen(request, timeout=config['timeout_seconds']) as response:
            data = json.loads(response.read(100000))
        choice, confidence = validate_answer(data)
        output.update(source='jev', proposed_choice=choice, confidence=confidence,
                      model=data.get('model'), jev_response=data, choice=choice, reason='jev_choice')
        if confidence < config['confidence_threshold']:
            output.update(choice='hold_review', reason='low_confidence')
        # A model cannot override observed faults, even with high confidence.
        if minimum == 'hold_review':
            output.update(choice='hold_review', reason='anomaly_policy_gate')
        elif minimum == 'retry_observation' and output['choice'] == 'continue':
            output.update(choice='hold_review', reason='unreadable_policy_gate')
    except Exception as exc:
        # Persist error class only: an HTTP error must not leak credentials.
        output.update(source='rules', choice=minimum if backend == 'auto' else 'hold_review',
                      reason='jev_error_' + type(exc).__name__)
    output['latency_seconds'] = round(time.monotonic() - started, 3)
    return output

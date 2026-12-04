"""Translate model-selected catalog slots into the existing reviewed patrol workflow."""
import importlib.util
from pathlib import Path
from uuid import uuid4

CLIENT = Path(__file__).resolve().parents[2] / 'control_checks/model09.py'


def stations_for(candidate, context):
    if (not isinstance(candidate, dict) or set(candidate) - {
            'task_type', 'targets', 'return_home', 'require_confirmation', 'order', 'checks'}
            or candidate.get('task_type') != 'inspect_inventory'
            or candidate.get('require_confirmation') is not True):
        raise ValueError('模型未返回受支持的仓储巡检意图')
    filters = candidate.get('targets')
    if not isinstance(filters, list) or not 1 <= len(filters) <= 16:
        raise ValueError('模型未明确给出可核对的巡检范围')
    catalog = context['slots']
    names = set()
    for scope in filters:
        if not isinstance(scope, dict) or not scope or set(scope) - {'rack','zone','level','slot_id'}:
            raise ValueError('模型返回了不支持的目标字段')
        if 'level' in scope and (type(scope['level']) is not int or scope['level'] not in (1,2)):
            raise ValueError('层号无效')
        selected = [s for s in catalog
                    if ('rack' not in scope or scope['rack'] == s['rack_id'])
                    and ('zone' not in scope or scope['zone'] == s['rack_id'][0])
                    and ('level' not in scope or f"L{scope['level']}" == str(s['level']))
                    and ('slot_id' not in scope or scope['slot_id'] == s['slot_id'])]
        if not selected:
            raise ValueError('模型所选目标不在当前货架目录中')
        names.update(s['station_id'].removeprefix('view:') for s in selected)
    return [s['internal_id'] for s in context['stations'] if s['internal_id'] in names]


def preview(bench, text, interpret=None):
    if not isinstance(text, str) or not 1 <= len(text.strip()) <= 200:
        raise ValueError('请输入 1–200 字的巡检任务')
    if bench.mode != 'PATROL' or bench.stop_latched():
        raise ValueError('请先切换到自动巡检模式，确认已停稳')
    if interpret is None:
        spec = importlib.util.spec_from_file_location('w268_messages', CLIENT)
        client = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(client)
        interpret = client.interpret
    response = interpret(text, audit=lambda row: None)
    if not response.get('ok'):
        if response.get('reason') == 'provider_http_error':
            raise ValueError(f'模型服务返回 HTTP {response.get("http_status")}，请检查 API Key、模型权限和服务配置')
        raise ValueError('未配置模型服务或模型暂不可用，自动巡检按钮仍可使用')
    stations = stations_for(response.get('candidate'), bench.context_payload())
    if not stations:
        raise ValueError('没有可执行的观察站')
    draft = {'run_id':bench.run.name, 'draft_id':uuid4().hex, 'revision':0}
    result = bench.task_preview('PATROL', bench.patrol_goals(stations), True, draft)
    if result.get('ok'):
        return {**result, 'stations':stations, 'planner':'LLM_SCOPE_NAV2_ROUTE'}
    return result

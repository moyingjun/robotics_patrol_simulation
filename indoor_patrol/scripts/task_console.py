#!/usr/bin/env python3
"""Select known places, preview a structured plan, or execute through Nav2."""
import argparse
import json
import sys
from pathlib import Path

from task_plan import LABELS, ROOT, PlanError, build_plan, load_registry, timestamp, validate_plan


def show(plan, registry):
    print('任务计划（仅导航；未包含视觉巡检）', flush=True)
    for step in plan['steps']:
        print(f"  {step['step_id']}. 前往 {registry['labels'][step['destination']]} "
              f"[{step['destination']}]", flush=True)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('command', nargs='?', choices=('list', 'plan', 'run', 'menu'), default='menu')
    source = parser.add_mutually_exclusive_group()
    source.add_argument('--places', nargs='+', help='A B C return，按输入顺序执行')
    source.add_argument('--plan-file', type=Path, help='读取已保存计划并重新校验')
    parser.add_argument('--timeout', type=float, default=90, help='每个目标的真实时间上限，秒')
    parser.add_argument('--project-root', type=Path, default=ROOT, help='使用独立场景目录；默认保留原室内样品')
    parser.add_argument('--cancel-after', type=float, help='验收用：目标接受后若干秒请求取消')
    args = parser.parse_args(argv)
    project_root = args.project_root.resolve()
    if not 0 < args.timeout <= 300:
        parser.error('--timeout 必须在 (0, 300] 内')
    if args.cancel_after is not None and not 0 <= args.cancel_after <= args.timeout:
        parser.error('--cancel-after 必须在 [0, timeout] 内')
    try:
        registry = load_registry(project_root)
        if args.command == 'list':
            for index, (name, point) in enumerate(registry['points'].items(), 1):
                print(f"{index}. {registry['labels'][name]}  ID={name}  map=({point['x']}, {point['y']})")
            return 0
        if args.command == 'menu':
            print('地点：' + '；'.join(f"{i}={registry['labels'][name]}" for i, name in enumerate(registry['points'], 1)) + '。输入 q 退出。')
            selections = input('输入编号或 A/B/C/return，多步骤用空格分隔：').strip()
            if selections.lower() == 'q':
                return 0
            args.places = selections.replace(',', ' ').split()
        if args.plan_file:
            plan = json.loads(args.plan_file.read_text(encoding='utf-8'))
            validate_plan(plan, registry)
        else:
            plan = build_plan(args.places, registry)
        show(plan, registry)
        folder = project_root / 'logs/tasks' / (plan['created_at'][:19].replace('-', '').replace(':', '').replace('T', '_')
                                       + '_' + plan['plan_id'][:8])
        # Replaying a saved plan must not overwrite its earlier evidence.
        if folder.exists():
            from uuid import uuid4
            folder = folder.with_name(folder.name + '_' + uuid4().hex[:6])
        folder.mkdir(parents=True, exist_ok=False)
        (folder / 'plan.json').write_text(json.dumps(plan, ensure_ascii=False, indent=2) + '\n', encoding='utf-8')
        print('PLAN', folder / 'plan.json', flush=True)
        execute = args.command == 'run'
        if args.command == 'menu':
            execute = input('输入 run 执行；其他输入只保存计划：').strip().lower() == 'run'
        if not execute:
            print('计划已校验和保存；未发送导航目标。')
            return 0
        from task_navigation import run_navigation
        result = run_navigation(plan, registry, folder, args.timeout, args.cancel_after)
        print('RESULT', json.dumps(result, ensure_ascii=False), flush=True)
        print('EVIDENCE', folder, flush=True)
        return 0 if result['outcome'] == 'succeeded' else 1
    except (PlanError, ValueError, OSError, KeyError) as exc:
        record = {'timestamp': timestamp(), 'outcome': 'rejected', 'reason': str(exc),
                  'command': args.command, 'places': args.places, 'motion_requested': False}
        from uuid import uuid4
        folder = project_root / 'logs/tasks'
        folder.mkdir(parents=True, exist_ok=True)
        evidence = folder / ('rejected_' + uuid4().hex[:12] + '.json')
        evidence.write_text(json.dumps(record, ensure_ascii=False, indent=2) + '\n', encoding='utf-8')
        print('REJECTED', str(exc), '\nEVIDENCE', evidence, flush=True)
        return 2


if __name__ == '__main__':
    sys.exit(main())

"""Register the small integration batch requested after the first partial batch.
No inference, credentials, claims or runtime locks are modified.
"""
import hashlib
import json
from pathlib import Path
import time

ROOT = Path(__file__).resolve().parents[3]
BATCH_ID = 'w26717-b-integration-20261201'
TASKS = {
    'proxy': (
        'DeepSeek Worker 代理校验修复',
        'W2.67-17-B 并行集成任务 proxy。只修改 artifacts/w2_67_17_b/integration/tools/api_proxy.py 和新建 integration/tests/test_api_proxy.py（后者也在同一 B 目录）。修复当前代理直接重写任意 Origin 的问题：仅允许 loopback 客户端、Host 为本代理实际端口的 localhost/127.0.0.1，POST 必须匹配请求 Host 的 http Origin，通过校验后再重写后端 Host/Origin；拒绝绝对 URL、异常或超限请求体，不转发被拒请求。多段完整路线预览可能超过原 timeout=30，将仅任务 preview 请求的上游超时提高到 300 秒，其他保持 30 秒，保留 ETag 与必要安全响应头。以离线 HTTP 假上游或等效测试验证同源接受、外部 Origin/伪造 Host/非 loopback 拒绝、ETag 和 preview 超时选择。保留 CLI 参数，用 __main__ 初始化或可注入配置使模块可测试，不要导入 ROS。当前运行时实际只有 5 轮，请立即批量读必要文件、集中修改并跑定向 unittest，最后简短返回修改和真实结果，不能只给建议。不要创建其他代理、不要启动服务/机器人/浏览器、不要安装依赖，不改凭据/配置/历史产物/其他文件。本批次 w26717-b-integration-20261201，任务 proxy。'
    ),
    'launcher': (
        'DeepSeek Worker 启停入口修复',
        'W2.67-17-B 并行集成任务 launcher。只允许修改 artifacts/w2_67_17_b/integration/run_w267_17_b.sh、integration/host/w267_17_b_stage.py、integration/host/w267_16_arbiter.py（全是 B 候选副本），可新建 B integration/tests/test_b_launcher.py。核查新 B 启动和停止入口的命名适配：procs 预检/残留检查必须覆盖 w267_17_b_stage.py 与 task_operator.py；arbiter 的父栈存活判断若只认旧 W16 stage，加入新 B stage，禁止降低原安全条件；按 PID 停止保留 SIGINT 等待、SIGTERM 等待、最后 SIGKILL，不能广泛 pkill。检查 stage 文件输出仍位于 B run、端口默认 8910/8911、stopflag /tmp/w267_17_b_stop。只修真实适配错误，不重构运动/导航链，不运行 Gazebo/ROS/Nav2/服务器。用可用 bash -n 验证 shell、Python AST 验证；若 Windows bash 不可用可用 wsl -d Ubuntu-24.04 -e bash -n 指定脚本（仅语法不启动栈）。当前运行时实际只有 5 轮，立即批量读这三个文件、集中 Edit，再一条命令做静态检查并返回。不能修改历史原件/生产资产/配置/凭据，不创建代理，不安装依赖。本批次 w26717-b-integration-20261201，任务 launcher。'
    ),
    'admission': (
        'DeepSeek Worker 采集占用回归',
        'W2.67-17-B 并行集成任务 admission。只修改 artifacts/w2_67_17_b/integration/tests/test_ai_reconfirm.py，必要时可修同目录上一级 host/task_workflow.py（都在 B integration 内）。现有 FakeBench 和14项测试可复用。给新增 _task_busy 的实际采集占用门补有意义的离线回归：worker patrol_status.capture_active=True 或 host active_capture 有值时，AI 与 PATROL 的 preview/start 必须拒绝；在预览成功后才开始采集则 start 拒绝且不消费 receipt，采集清空后同张未过期票可以启动；终态 AI 仍有采集占用时不得抢占。也验证无采集时仍按原流程准入，不放宽 STOP、engine、owner 门。不要测试镜像实现，不导入或启动 ROS/Gazebo/Nav2，不改其他文件。当前运行时实际只有5轮，先批量读两文件，然后集中补测试并运行 python -m unittest discover -s artifacts/w2_67_17_b/integration/tests -p test_ai_reconfirm.py -v，简短返回真实通过数与改动，不只给建议。不改配置/凭据/历史/冻结资产，不创建其他代理，不安装依赖。本批次 w26717-b-integration-20261201，任务 admission。'
    ),
}

def main():
    path = ROOT / '.claude/worker-batch.json'
    previous = json.loads(path.read_text(encoding='utf-8'))
    if previous.get('batch_id') == BATCH_ID:
        raise SystemExit('Integration batch already registered; no refresh or retry.')
    if previous.get('batch_id') != 'w26717-b-parallel-20261201':
        raise SystemExit('Unexpected existing batch; leave unchanged.')
    archive = Path(__file__).resolve().parent / 'previous_batch_registration.json'
    if archive.exists():
        raise SystemExit('Previous registration already archived; do not repeat.')
    archive.write_text(json.dumps(previous, ensure_ascii=False, indent=2)+'\n', encoding='utf-8')
    payload = {
        'batch_id': BATCH_ID,
        'session_id': 'f40d278d-8ad7-461b-bd58-5036d027d3c8',
        'expires_at': time.time()+7200,
        'authorized_user_request': '你觉得应该怎么分配并行任务，不要都卡死在这条线上，我们要加快进度',
        'tasks': [
            {'task_id': key, 'description': description,
             'prompt_sha256': hashlib.sha256(prompt.encode('utf-8')).hexdigest()}
            for key, (description, prompt) in TASKS.items()
        ],
    }
    path.write_text(json.dumps(payload, ensure_ascii=False, indent=2)+'\n', encoding='utf-8')
    print(json.dumps({'batch_id': BATCH_ID, 'tasks': len(TASKS), 'model_requests': 0}))

if __name__ == '__main__':
    main()

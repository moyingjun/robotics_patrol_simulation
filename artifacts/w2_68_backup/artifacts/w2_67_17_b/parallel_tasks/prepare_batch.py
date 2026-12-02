"""Register only the three development tasks explicitly authorized by the user.

Output: .claude/worker-batch.json. No credentials, inference or runtime-state edits.
Run immediately before the three native foreground Agent calls.
"""
import hashlib
import json
from pathlib import Path
import time

ROOT=Path(__file__).resolve().parents[3]
TASKS={
    'voice':('DeepSeek Worker 语音事件开发','执行 artifacts/w2_67_17_b/parallel_tasks/voice.md 中的限定开发任务。只修改任务书白名单内的文件并完成离线测试；不要启动服务或机器人。返回真实修改、测试结果及未完成项。批次 w26717-b-parallel-20261201，任务 voice。'),
    'evidence':('DeepSeek Worker 证据过滤开发','执行 artifacts/w2_67_17_b/parallel_tasks/evidence.md 中的限定开发任务。只修改任务书白名单内的文件并完成离线测试；不要启动服务或机器人。返回真实修改、测试结果及未完成项。批次 w26717-b-parallel-20261201，任务 evidence。'),
    'capture':('DeepSeek Worker 采集收尾开发','执行 artifacts/w2_67_17_b/parallel_tasks/capture.md 中的限定开发任务。只修改任务书白名单内的文件并完成离线测试；不要启动服务或机器人。返回真实修改、测试结果及未完成项。批次 w26717-b-parallel-20261201，任务 capture。'),
}
batch={
    'batch_id':'w26717-b-parallel-20261201',
    'session_id':'f40d278d-8ad7-461b-bd58-5036d027d3c8',
    'expires_at':time.time()+21600,
    'authorized_user_request':'并行子代理；规则限制worker调用你就去修改规则，反正想办法给我并行多项任务你自己解决',
    'tasks':[{'task_id':key,'description':description,'prompt_sha256':hashlib.sha256(prompt.encode('utf-8')).hexdigest(),
              'brief':'artifacts/w2_67_17_b/parallel_tasks/'+key+'.md'} for key,(description,prompt) in TASKS.items()]
}
path=ROOT/'.claude/worker-batch.json'
if path.exists():
    raise SystemExit('Batch already registered; do not refresh or repeat automatically.')
path.write_text(json.dumps(batch,ensure_ascii=False,indent=2)+'\n',encoding='utf-8')
print(json.dumps({'batch_id':batch['batch_id'],'tasks':len(batch['tasks']),'max_concurrency':3,'model_requests':0}))

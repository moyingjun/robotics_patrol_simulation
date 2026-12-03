# W2.67-INTEGRATION-01-R2 统一启动链离线收尾

本轮在原有隔离候选中完成启动清理、运行身份校验和 `current_run.json` 生命周期。入口仍为 [run_integrated.sh](artifacts/w2_67_22/run_integrated.sh)，保持 `stack-only` 模式。W2.60、动态障碍逻辑、其他候选和正式工程均未修改。Collector R3 与 24-B-R1 保留原有接入状态。

## 已实现

- **退出清理。** `EXIT`、`INT` 和 `TERM` 进入同一收尾流程。拿到已核对身份的 `live.path` 后使用原有 `control/finalize`；发布前向本次 stage 送 `TERM`，由 stage 的既有信号处理进入原有 STOP 和 cleanup。清理结束后才回收已退出的子任务。超时分支对本启动器的子任务升级信号，异常残留清理要求精确匹配 `W260_RUN_TOKEN=<run_id>`，并以 Linux pidfd 固定进程身份。工作台、代理、stage 等待和归档复制使用有限等待。
- **运行身份。** 工作台状态响应须满足 `payload.run_id == rid`。启动工作台前和写入 `ACTIVE` 前检查 `live/run_meta.json`、`c2-preflight.json` 中的 `run_id`。缺失、无效或不一致的身份终止启动。
- **生命周期。** 单个候选启动器用文件锁维护 `current_run.json`。有效启动请求取得锁后写 `STARTING`，工作台就绪后写 `ACTIVE`，通过原 STOP 和 cleanup 结论核对后写 `FINISHED`。启动失败、信号中断或收尾失败写 `FAILED`。JSON 以同目录临时文件加原子替换写入。终态将 `live`、`proxy_url` 置空并移除临时路径指针。旧版派生脚本保留用于上游接线核对，现有候选路径已存在时拒绝覆盖。

## 验证证据

| 等级 | 结果 | 覆盖 |
| --- | --- | --- |
| `OFFLINE_VERIFIED` | PASS | 原有 Python 17/17，新增 RECHECK 与 MAP_NAV 正向准入 2/2。验证通过后派发给桩后端或桩 operator。 |
| `BASH_VERIFIED` | 本机 Git Bash PASS | `bash -n` 及 6 个隔离运行用例。发布 `live.path` 前 TERM 收尾、工作台身份错误、两处文件身份错误、就绪响应后预检身份变化、正常停止并归档。夹具从旧 `ACTIVE` 记录开始，检查本次 run 的终态和临时路径清除。 |
| `BASH_VERIFIED` | Ubuntu / WSL 本轮未验证 | 沿用 R1 所记录的 `Wsl/E_ACCESSDENIED`。本轮未调用 WSL。 |
| `READY_FOR_STACK_ONLY` | 否 | 本轮证据限于本机离线验证。Ubuntu 的真实独占锁、命名空间、强制清理和实体停稳仍待验证。 |

[原始测试日志](OFFLINE_TESTS.log) · [启动器夹具](test_integrated_launcher.sh) · [准入测试](test_admission_integration.py)

Bash 夹具运行实际启动脚本及其内嵌 Python。ROS 命令、stage、工作台、代理、过程检查和 HTTP 响应均使用测试桩。发布前 `TERM` 路径以本机 Bash 桩进程验证，`INT` 和 Linux pidfd 强制升级没有真实运行证据。没有启动 ROS、Gazebo、Nav2 或 LIVE，也没有发送真实导航或 STOP 请求。

## Collector R3 归档接口

以 `artifacts/w2_67_22/runs/<run_id>/` 为持久化归档目录。`current_run.json` 的 `dest` 指向该目录，终态同时写入其中的 `launcher_result.json`。该文件携带 `run_id`、`state`、`started_at`、`finished_at` 和 `exit_code`。Collector 后续可按相同 `run_id` 关联归档中的 `run_meta.json`、`c2-preflight.json`、任务证据、`control/cancel_result.json` 和 `cleanup.json`。`FAILED` 归档可能缺少未产生的阶段回执，`FINISHED` 表示启动器正常收尾，任务终态需从任务证据独立核对。

交付清单按候选目录生成一次。 [SHA256SUMS](SHA256SUMS)

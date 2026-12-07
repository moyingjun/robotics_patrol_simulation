# W2.70.3-D CTO 历史消费者退役确认表（13 项 UNKNOWN）

**当前状态**：全部三批共计 13 项均已完成 CTO 批复与收口（`U-01/02/03/04/05/06/07/08/09 = RETIRED`，`U-10 = CONFIRMED_INDEPENDENT`，`U-11/U-12/U-13 = UNSUPPORTED_BY_POLICY / EXTERNAL_USAGE_UNKNOWN` 残余风险获 CTO 接受；未决 `UNKNOWN = 0`），三批均已 **`SOURCE_RELEASED`**。  
**永久保留原则**：退役仅代表**停止在 C 盘旧目录直接执行**；所有历史源码、历史测试与运行证据均永久保留于冻结历史树或 D 盘规范归档，不因退役而删除。

---

## A 组：已有正式工程替代，建议 CTO 确认退役的冻结执行入口（6 项）

| 编号 | 批次 | 原始路径 | 具体功能 | 正式替代 | 退役后影响 | 影响历史复现？ | 建议处置方式 | CTO 决策状态 |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| **U-01** | W2.60 | `robotics_patrol_simulation/artifacts/w2_60_patrol_manager/{web/server_w260.py,ready/run_w260_live.sh}` | 旧 W2.60 Web 控制台与同树续跑启动器（会写回原 `runs/`） | **有**：正式仓 `modules/mission_manager/{web/server_w260.py,ready/run_w260_live.sh,tools/history_paths.py}` | 仅停用 C 盘旧入口，正式只读查阅与 `working-copy` 续跑不受影响 | 否（D 盘归档 + 恢复副本完整可用） | 确认退役旧执行入口，保留源码 | `UNKNOWN`（待 CTO 批准：`[ ] 批准退役`） |
| **U-02** | W2.60 | `毕业设计/artifacts/w2_61_final_console/web/server.py` + `w2_64_final_demo/demo.py` | W2.61 控制台与 W2.64 叠层演示（源码确认 `demo.py` 导入 W2.61 间接扫描 `W260/runs`） | **有**：正式工作台 `serve_session.py` + `modules/reporting/host/gateway_candidate.py` + `history_paths.py` | 不再启动旧独立演示，正式工作台覆盖全部功能 | 否（历史运行已归档） | 确认退役旧演示执行入口，保留源码 | `UNKNOWN`（待 CTO 批准：`[ ] 批准退役`） |
| **U-03** | W2.60 | `毕业设计/artifacts/w2_62_console_integration`（依赖 W2.61 `/api/mission/resume`） | W2.62 跨版本兼容续跑流程 | **有**：正式 `run_w260_live.sh`（独立 `working-copy` 续跑） | 停止旧续跑入口，无生产影响 | 否（历史结果只读留存） | 随 U-02 一并确认退役，保留源码与报告 | `UNKNOWN`（待 CTO 批准：`[ ] 批准退役`） |
| **U-04** | W2.67-17-B | `robotics_patrol_simulation/artifacts/w2_67_19/tools/preview.py` | 硬编码相对路径 `../w2_67_17_b/integration/runs/w26717b_20261201T112450_b0b366de` 的离线预览 | **有**：正式仓 `modules/obstacles_and_voice/tools/preview.py`（默认直读 D 盘归档，实测零写入通过） | 仅停用旧路径预览，正式离线预览已 100% 替代 | 否（正式 `preview.py` 实测通过） | 已确认退役旧预览入口，保留全部源码与证据 | **`RETIRED`**（CTO 2026-12-06 批准） |
| **U-05** | W2.67-17-B | `robotics_patrol_simulation/artifacts/w2_67_17_b/integration/{run_w267_17_b.sh,host/*}` | W2.67-17-B 阶段写入型仿真启动器与 Workbench | **有**：正式仓 `serve_session.py` + `modules/session_launch/run_integrated.sh` | 仅停用阶段旧启动器，避免误写历史运行 | 否（如需复现可用 D 盘独立 `working-copy`） | 已确认退役旧启动器，保留全部源码与证据 | **`RETIRED`**（CTO 2026-12-06 批准） |
| **U-06** | W2.68.2 single | `毕业设计/artifacts/w2_68_2_single/{serve_session.py,round_session.py,artifacts/w2_67_25/host/report_handoff.py}` | 旧单轮交付入口及未隔离的旧 `report_handoff.py`（会向归档写 `collector_fallback`） | **有**：正式仓 `serve_session.py`、`backend/round_session.py`、已加固的 `modules/reporting/host/report_handoff.py` | 停止旧不安全入口，彻底消除归档回写风险 | 否（D 盘归档 + 独立 `working-copy` + 正式 `report_handoff.py` 12 项实测通过） | 已确认退役旧入口，源码永久保留于 D 盘归档 | **`RETIRED`**（CTO 2026-12-07 批准） |

---

## B 组：保留历史代码但不再直接针对 C 盘原件执行的测试与构建工具（3 项）

| 编号 | 批次 | 原始路径 | 具体功能 | 正式替代 | 退役后影响 | 影响历史复现？ | 建议处置方式 | CTO 决策状态 |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| **U-07** | W2.60 | `毕业设计/artifacts/w2_63_codex_audit/offline_tests.py` | 跨版本离线审计测试（从旧 `W260/runs` 读 `w260_20261122_134256_webe9f6` 六项证据后复制到 scratch） | **部分**：正式仓已有 `test_w260_offline.py`（30 项 138 断言）与 46 项离线回归，历史跨版本专项测试归档留存 | 不再直接读 C 盘旧 runs；若未来需复跑须指向 D 盘恢复副本 | 极低（证据已在 D 盘完整保存） | 确认停止日常执行，保留源码；按需复跑时改用 D 盘索引 | `UNKNOWN`（待 CTO 批准：`[ ] 批准退役`） |
| **U-08** | W2.60 | `毕业设计/artifacts/w2_64_claude_adapter/tools/build_fixtures.py` | 从 4 个旧 W2.60/W2.57 运行抽取测试夹具到 `tests/fixtures` | **部分**：已生成的 `tests/fixtures` 仍保留，仅重建工具硬编码 C 盘旧路径 | 仅影响未来从零重建旧夹具；不破坏已有夹具 | 极低（源运行全在 D 盘归档） | 确认停止针对 C 盘执行，保留源码；重建时改读 D 盘 | `UNKNOWN`（待 CTO 批准：`[ ] 批准退役`） |
| **U-09** | W2.60 | `robotics_patrol_simulation/artifacts/w2_60_patrol_manager/r1_scratch/run_{pause,resume,vision}_test.py` | W2.60-R1 阶段真实仿真测试脚本（含 WSL C 盘绝对路径） | **有**：历史实测结论已定格于 `W2.60-R1_REPORT.md` 与 `run_evidence.json` | 仅停用阶段一次性测试脚本 | 否（原报告与 5 条 `w260r1_*` 运行均在 D 盘归档） | 确认退役执行脚本，保留源码与报告只读 | `UNKNOWN`（待 CTO 批准：`[ ] 批准退役`） |

---

## C 组：共享别名及外部 Agent / 私有脚本（4 项，需 CTO 审批窗口确认）

| 编号 | 批次 | 原始路径 | 具体功能 | 正式替代 | 退役后影响 | 影响历史复现？ | 建议处置方式 | CTO 决策状态 |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| **U-10** | W2.68.2 single | `毕业设计/artifacts/w2_68_2_final/artifacts/w2_67_22/{runs,reports}/*`（6 条 WSL 别名） | 与 `w2_68_2_single` 共同指向 `w2_68_2_round_lifecycle` 下 6 个物理目录 | **有**：D 盘 `w2_68_2_round_lifecycle_shared` + `W2682_PATH_MAP.json` | 实测确认 `w2_68_2_final` 引用 `single` 为 0；释放 `single` 后 6 条别名 6/6 仍正常解析 | 否（6 个物理目标 863 文件原地完好且 D 盘已归档） | 已实测确认不依赖 `single` 本体 | **`CONFIRMED_INDEPENDENT`**（CTO 2026-12-07 确认） |
| **U-11** | W2.60 | 外部 Agent / 私有脚本（W2.60 范围） | 未纳入仓库的本地脚本、命令行历史或外部 Agent 配置 | 正式入口 `history_paths.py` | 仓库静态扫描无法证明不存在 | 否 | 结合管理员 `handle64.exe` 0 占用核查后由 CTO 审批窗口确认关闭 | `UNKNOWN`（待 CTO 批准：`[ ] 确认关闭`） |
| **U-12** | W2.67-17-B | 外部 Agent / 私有脚本（W2.67-17-B 范围） | 未纳入仓库的本地脚本或外部 Agent 配置 | 正式入口 `modules/obstacles_and_voice/tools/preview.py` | 正式停止支持外部旧调用，不保证旧脚本兼容（不声称已证明外部调用不存在） | 否 | 停止支持，CTO 明确接受残余风险 | **`UNSUPPORTED_BY_POLICY / EXTERNAL_USAGE_UNKNOWN`**（CTO 2026-12-06 接受残余风险） |
| **U-13** | W2.68.2 single | 外部 Agent / 私有脚本（W2.68.2 single 范围） | 未纳入仓库的本地脚本或外部 Agent 配置 | 正式入口 `modules/reporting/host/report_handoff.py` + `W2682_PATH_MAP.json` | 正式停止支持外部旧调用，不保证旧脚本兼容（不声称已证明外部调用不存在） | 否 | 停止支持，CTO 明确接受残余风险 | **`UNSUPPORTED_BY_POLICY / EXTERNAL_USAGE_UNKNOWN`**（CTO 2026-12-07 接受残余风险） |

---

## CTO 快捷批复栏（按批次或按组授权）

- **第一批（W2.67-17-B，实测释放 6.617 GiB）**：`U-04/U-05 RETIRED`，`U-12` 停止支持且残余风险已接受 `[x] 已释放（2026-12-06）`
- **第二批（W2.68.2 single，实测释放 9.647 GiB）**：`U-06 RETIRED`，`U-10 CONFIRMED_INDEPENDENT`，`U-13` 停止支持且残余风险已接受 `[x] 已释放（2026-12-07）`
- **第三批（W2.60，实测释放 3.938 GiB）**：`U-01/02/03/07/08/09 RETIRED`，`U-11` 停止支持且残余风险已接受 `[x] 已释放（2026-12-07）`

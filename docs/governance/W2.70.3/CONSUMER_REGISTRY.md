# W2.70.3-C 三批历史资产统一消费者登记表

**核验时间**：2026-12-06T10:02:27Z ｜ **正式工程基线**：`robotics_patrol_simulation_github`（`governance/w2.70` / `e17b792`）

**状态口径**：
- `ACTIVE`：仍在正式运行或日常使用（且尚未迁移）。
- `MIGRATED`：已切换到 D 盘规范归档、独立 `working-copy` 或独立 `output`，脱离 C 盘旧源目录。
- `RETIRED`：已由 CTO 明确确认退役，保留历史代码/证据不再执行。
- `UNKNOWN`：冻结历史树或外部使用情况尚未由维护方/CTO 最终确认，**严禁直接标为 `RETIRED`**。

**正式仓全量扫描结果（实测）**：扫描 `robotics_patrol_simulation_github` 全部源码/脚本/配置（排除 `packages/` 与 `docs/`），对三批 C 盘源目录的依赖命中为 **0**（唯一命中 `modules/mission_manager/tools/history_paths.py:9` 已指向 `D:\robotics_patrol_archive\legacy_runs_20261203\w2_60_patrol_manager\runs`）。

---

## 一、W2.60 Patrol Manager（34,153 文件 / 4,465,917,024 B NTFS 分配）

| 消费者类别 | 入口 / 路径 | 状态 | 读写行为、替代路径与处置说明 |
| --- | --- | --- | --- |
| 正式源码引用 | `serve_session.py`、`backend/round_session.py`、`modules/workbench_runtime/history_view.py` | **MIGRATED** | 读取正式会话归档与 `missions`，不依赖 C 盘 `w2_60_patrol_manager/runs`。 |
| 正式历史索引与评分器 | `modules/mission_manager/tools/history_paths.py`、`score_w260.py` | **MIGRATED** | 统一解析 D 盘两处物理源（38 个 `run_id`），JSON 输出强制落入独立 `output/`，写归档被拒。 |
| 正式历史控制台与续跑入口 | `modules/mission_manager/web/server_w260.py`、`ready/run_w260_live.sh` | **MIGRATED** | 只读历史证据走 D 盘索引；续跑强制校验独立 `working-copy`，新运行写正式模块独立目录。 |
| 正式隔离验收适配器 | `modules/control_validation/isolated.sh`、`modules/mission_ui/isolated.sh` | **MIGRATED** | W2.70.6 已适配新启动器，输出指向各自隔离目录，拒绝直接续跑归档。 |
| 历史报告 / 论文取证索引 | 论文 E-04、项目证据表、`W2.60-R1_REPORT.md` | **MIGRATED** | 只读查阅文档；原 `runs/<run_id>` 统一改由 `history_paths.py read <run_id>` 定位 D 盘规范归档。 |
| 历史控制台 / 续跑入口（冻结） | `robotics_patrol_simulation/artifacts/w2_60_patrol_manager/{web/server_w260.py,ready/run_w260_live.sh}`（`U-01`） | **RETIRED** | 2026-12-07 获 CTO 批准正式退役旧执行入口，保留历史源码与证据。 |
| 历史控制台（冻结） | `毕业设计/artifacts/w2_61_final_console/web/server.py` + `w2_64_final_demo/demo.py`（`U-02`） | **RETIRED** | 2026-12-07 获 CTO 批准正式退役旧演示入口，保留历史源码与证据。 |
| 历史续跑兼容流程（冻结） | `毕业设计/artifacts/w2_62_console_integration`（`U-03`） | **RETIRED** | 2026-12-07 获 CTO 批准正式退役，保留历史源码与报告。 |
| 历史测试脚本（冻结） | `毕业设计/artifacts/w2_63_codex_audit/offline_tests.py`（`U-07`） | **RETIRED** | 2026-12-07 获 CTO 批准停止对 C 盘执行，保留源码；按需复跑改读 D 盘索引。 |
| 历史构建工具（冻结） | `毕业设计/artifacts/w2_64_claude_adapter/tools/build_fixtures.py`（`U-08`） | **RETIRED** | 2026-12-07 获 CTO 批准停止对 C 盘执行，保留源码与已有夹具。 |
| 历史测试脚本（冻结） | `w2_60_patrol_manager/r1_scratch/run_{pause,resume,vision}_test.py`（`U-09`） | **RETIRED** | 2026-12-07 获 CTO 批准退役执行脚本，保留源码与 `W2.60-R1_REPORT.md` 只读。 |
| 外部 Agent / 未登记脚本 | 私有脚本、历史命令或外部 Agent 配置（`U-11`） | **UNSUPPORTED_BY_POLICY / EXTERNAL_USAGE_UNKNOWN** | 2026-12-07 获 CTO 决定停止支持并明确接受残余风险（不标为 RETIRED、不声称外部调用不存在）。 |

**W2.60 统计**：`ACTIVE = 0` ｜ `MIGRATED = 5` ｜ `RETIRED = 6` ｜ `UNSUPPORTED_BY_POLICY / EXTERNAL_USAGE_UNKNOWN（CTO 风险已接受）= 1` ｜ **`UNKNOWN（未决）= 0`**。

---

## 二、W2.67-17-B（72,922 文件 / 7,121,714,560 B NTFS 分配）

| 消费者类别 | 入口 / 路径 | 状态 | 读写行为、替代路径与处置说明 |
| --- | --- | --- | --- |
| 正式源码 / 离线预览 | `modules/obstacles_and_voice/tools/preview.py` | **MIGRATED** | 已改为优先读 `W26717B_ARCHIVE_RUN`、默认直读 D 盘规范归档 `w2_67_17_b/runs/w26717b_20261201T112450_b0b366de`；实测只读零写入、`fake_actuation` 纯内存。 |
| 正式测试 / 启动链 | 正式仓库其余全部 `.py`/`.sh`/`.cmd` | **MIGRATED** | 全仓扫描 0 引用 C 盘 `w2_67_17_b/integration/runs`。 |
| 历史预览脚本（冻结） | `robotics_patrol_simulation/artifacts/w2_67_19/tools/preview.py`（`U-04`） | **RETIRED** | 2026-12-06 获 CTO 批准正式退役；保留全部历史源码与证据，不再作为运行入口。 |
| 历史启动器与控制台（冻结） | `robotics_patrol_simulation/artifacts/w2_67_17_b/integration/{run_w267_17_b.sh,host/*}`（`U-05`） | **RETIRED** | 2026-12-06 获 CTO 批准正式退役；保留历史启动器与原始证据，不再支持旧 C 盘路径启动。 |
| 外部 Agent / 未登记脚本 | 私有脚本、历史命令或外部 Agent 配置（`U-12`） | **UNSUPPORTED_BY_POLICY / EXTERNAL_USAGE_UNKNOWN** | 2026-12-06 获 CTO 决定停止支持外部旧调用并明确接受残余风险（不声称已证明外部调用不存在，不标为 RETIRED）。 |

**W2.67-17-B 统计**：`ACTIVE = 0` ｜ `MIGRATED = 2` ｜ `RETIRED = 2` ｜ `UNSUPPORTED_BY_POLICY / EXTERNAL_USAGE_UNKNOWN（CTO 风险已接受）= 1` ｜ **`UNKNOWN（未决）= 0`**。

---

## 三、W2.68.2 single（4,470 本体文件 / 10,390,835,920 B NTFS 分配；另 6 共享目标 863 文件）

| 消费者类别 | 入口 / 路径 | 状态 | 读写行为、替代路径与处置说明 |
| --- | --- | --- | --- |
| 正式报告生成器 | `modules/reporting/host/report_handoff.py` | **MIGRATED** | 已加固只读规范归档写阻断（拒绝 `out` / `collector_fallback` 写入 `D:\毕业设计_归档` 等）、自动重定向 fallback 至独立 `output/`，支持 `--expected-dest` 校验迁移后历史运行；12 项实测通过。 |
| 目录联接与符号链接（恢复副本） | `W2682_PATH_MAP.json` 与 `working-copy/artifacts/w2_67_22/{runs,reports}/*` | **MIGRATED** | 6 条 WSL 符号链接在独立恢复副本内重建为仅指向 `working-copy-shared` 的相对链接，脱离 C 盘与 D 盘规范归档；6 个共享目标已一次性归档至 `D:\毕业设计_归档\w2_68_2_round_lifecycle_shared`。 |
| 历史启动器 / 控制台 / 报告脚本（冻结） | `毕业设计/artifacts/w2_68_2_single/{serve_session.py,round_session.py,artifacts/w2_67_25/host/report_handoff.py}`（`U-06`） | **RETIRED** | 2026-12-07 获 CTO 批准正式退役；历史源码与证据永久保留在 D 盘规范归档。 |
| 历史符号链接别名（冻结） | `毕业设计/artifacts/w2_68_2_final/artifacts/w2_67_22/{runs,reports}/*`（6 条别名，`U-10`） | **CONFIRMED_INDEPENDENT** | 2026-12-07 实测确认不依赖 `w2_68_2_single`（引用计数 0）；释放 `single` 后 6/6 仍正常解析至 `w2_68_2_round_lifecycle`。 |
| 外部 Agent / 未登记脚本 | 私有脚本、历史命令或外部 Agent 配置（`U-13`） | **UNSUPPORTED_BY_POLICY / EXTERNAL_USAGE_UNKNOWN** | 2026-12-07 获 CTO 决定停止支持外部旧调用并明确接受残余风险（不声称已证明外部调用不存在，不标为 RETIRED）。 |

**W2.68.2 single 统计**：`ACTIVE = 0` ｜ `MIGRATED = 2` ｜ `RETIRED = 1` ｜ `CONFIRMED_INDEPENDENT = 1` ｜ `UNSUPPORTED_BY_POLICY / EXTERNAL_USAGE_UNKNOWN（CTO 风险已接受）= 1` ｜ **`UNKNOWN（未决）= 0`**。

---

## 四、W2.70.3-D 退役审查索引

三批共计 13 项 `UNKNOWN` 已按 A（已有正式替代，6 项）/ B（保留代码但停止 C 盘执行，3 项）/ C（共享别名与外部调用，4 项）完成逐项审查与影响分析，详见 [CTO_RETIREMENT_APPROVAL.md](CTO_RETIREMENT_APPROVAL.md)。全部 13 项在 CTO 正式批复前维持 **`UNKNOWN`**，不得提前改为 `RETIRED`。

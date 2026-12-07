# W2.70.6 W2.60 历史消费者收口与最终审查

**BLOCKED。** 正式工作台和已维护的历史读取入口已脱离 C 盘历史 runs。冻结入口的实际使用范围仍有待确认。当前 Windows 会话缺少完成全局句柄核查所需的管理员令牌。

## 消费者与处置

| 入口 | 分类 | 调用依据、读写行为和处置 |
| --- | --- | --- |
| 现行工作台和巡检管理器 | ACTIVE | README 与 INSTALL 指向 `serve_session.py`，外层会话调用集成启动器，巡检 worker 从正式模块导入管理器。历史页读取自身会话归档和任务清单。用 WSL 实际执行 `serve_session.py --help` 成功。 |
| 正式历史索引与评分器 | ACTIVE | `history_paths.py read`、`score_w260.py --run-id` 是明确的历史查阅和评分入口。两个 D 盘来源由同一个解析器选择，评分输出使用独立 output。 |
| 正式 W2.60 控制台与启动器 | ACTIVE | `run_w260_console.sh` 启动 `server_w260.py`，后者使用正式启动器。历史列表、详情、证据读取走索引，续跑由正式校验器准入独立 working-copy，库存刷新写工作台 state。用途是维护和复核旧记录，日常生产工作台依现行文档启动。 |
| 正式 STOP 和隔离验收适配器 | ACTIVE | `prepare_formal.py` 从正式启动器派生验收脚本。发现 `modules/control_validation/isolated.sh`、`modules/mission_ui/isolated.sh` 仍按旧文本查找默认输出位置。现已适配新启动器，输出继续指向各自隔离目录，继承的直接续跑请求被拒绝。原有在隔离输出中装载测试 checkpoint 的分支保留。两处文本变换实测通过，Bash 语法通过，仿真未启动。 |
| 冻结 W2.60 原控制台和旧续跑 | UNKNOWN | 原 `server_w260.py` 读取同树 runs，旧启动器会修改原运行的日志、检查点等。正式对应功能已有替代。历史启动命令仍留存，外部使用方待确认。建议退役旧可执行入口，保留源码和证据。 |
| 冻结 W2.61 历史入口及 W2.64 演示调用方 | UNKNOWN | W2.61 发现函数拼接 `W260 / 'runs'`。找到真实历史调用链，W2.64 `demo.py` 从同级 W2.61 加载目录发现函数，README 也记录回到 W2.61 的操作。当前有无继续用这些独立演示还待确认。现行工作台使用正式会话入口，W2.60 证据从索引查阅。 |
| 冻结 W2.62 兼容流程 | UNKNOWN | W2.62 报告记录其实现落在 W2.61 的 `/api/mission/resume`。从旧 W2.60 读取检查点，在新 W2.61 尝试中写入输出。建议随 W2.61 旧续跑一起退役，历史结果转为查阅。 |
| 冻结 W2.63 `offline_tests.py` | UNKNOWN | 原用例按旧 W260 根读取 `w260_20261122_134256_webe9f6` 的六项证据，再复制到 scratch，修改 scratch 配置。正式 W2.60 有管理器回归，但此用例覆盖的历史跨版本适配仍需维护方决定是否复跑。按需复跑可使用索引取输入，再写独立副本。 |
| 冻结 W2.64 `tools/build_fixtures.py` | UNKNOWN | 自身 README 仍列为 fixture 重建工具。四个 W2.60 输入硬编码旧路径，输出含 PROVENANCE 和 INDEX。已有 fixture 的读取与重新构建属于不同操作。需要重建时应从索引读取各 run，并输出到独立位置。 |
| 冻结 W2.60-R1 历史测试工具和原报告 | UNKNOWN（执行）/ READ_ONLY（证据） | `r1_scratch/run_pause_test.py`、`run_resume_test.py`、`run_vision_test.py` 有 WSL C 盘绝对根及相对 runs 拼接，能启用旧运行流程。原报告和 run_evidence 可直接查阅，逐 run 证据改从 D 盘索引打开。建议退役执行脚本。 |
| 论文、历史报告与项目证据索引 | READ_ONLY | 论文 E-04 和项目证据表指向 W2.60-R1 原报告及汇总，两者在释放目标外。原报告中的 `runs/<run_id>` 应使用本报告登记的索引命令定位。冻结论文及证据原文保留。 |
| W2.70.3–5 清单与恢复计划 | READ_ONLY | C 盘原路径作为比对坐标。W2.70.4 的逐文件映射用于恢复，从两处 D 盘档案读取，分配独立的输出与副本。 |
| 未登记外部工具和 Agent 调用 | UNKNOWN | 项目内读到的调用链和当前进程快照有明确边界。私有脚本、历史启动习惯及动态参数无法据仓库搜索判定退役。 |

此表没有将任何未经确认的旧工具标为 RETIRED。已识别正式替代路径，旧执行入口的退役建议需由 CTO 确认。冻结工具原样保留。

## 证据读取与复核

在正式仓库根目录，使用以下现有入口。论文中记录的具体 run_id 可直接代入。

```powershell
python -B modules/mission_manager/tools/history_paths.py read w260_20261122_131116_web047f
python -B modules/mission_manager/tools/score_w260.py --run-id w260_20261122_131116_web047f
```

正式历史 HTTP 路径为 `/api/run?id=<run_id>` 和 `/api/run/artifact?id=<run_id>&file=<运行内相对路径>`。报告原文继续从原报告位置查阅。评分生成物进入独立 output，需写入历史运行时使用已验证的 working-copy。本轮重跑确认索引完整覆盖 38 个 run_id，两处归档的报告、JSON 和 JPEG 均通过 HTTP 读取，历史评分为 14/14。路径隔离单元测试通过，独立副本可写并已移除探针。W2.70.5 的实际写入拒绝及管理器 30 项、138 断言记录仍适用。本轮的运行证据均为离线或本机只读 HTTP。

## Windows 全局句柄

Windows 当前令牌管理员角色检查为 False，完整性 SID 为 `S-1-16-8192`（中等完整性）。当前会话中未从 PATH 找到 Sysinternals Handle 或 Process Explorer。未尝试绕过权限。Windows CIM 和 WSL 进程命令行采样未发现指定 W2.60 启动器、旧控制台、巡检节点、评分器或 fixture 重建程序；这份采样不包含完整句柄表。

全局文件、目录以及仅查询元数据的句柄仍未核查。W2.70.5 的文件共享探测结果只能用于其原始口径。此项为 **BLOCKED**。

## 数据和容量

W2.70.3/4/5 是基线。C 盘精确范围为旧工程 `artifacts/w2_60_patrol_manager/runs`。D 盘规范路径为 `D:\robotics_patrol_archive\legacy_runs_20261203\w2_60_patrol_manager\runs`，复用 run 位于 `D:\robotics_patrol_archive\w2_60\w260_20261122_131116_web047f`。

- C 盘 34,153 文件与 288 目录（含根）的路径集合、大小、逐文件 SHA256 以及文件和目录 mtime 与源清单匹配。
- D 盘两物理来源合并覆盖 34,153 文件和 288 目录，按源清单复核路径、大小、文件 SHA256 和文件 mtime。D 盘的 288 个目录时间戳与 C 源清单不同，归档目录树与文件内容的校验口径独立。未获得可用于本轮确认 D 盘目录历史 mtime 的独立逐目录基线。
- C 盘文件均是单链接。用 `FileStandardInfo.AllocationSize` 重新实测预计释放 **4,465,917,024 B（4.159 GiB）**。目录索引和整卷变化未纳入估计。

## 回退与审批

原 C 树仍在，本轮仅调整两条正式隔离验收脚本中的路径替换。需回退时按这两处差异还原。未来如经单独批准释放后发现遗漏，按 W2.70.4 逐文件映射将需要的 run 恢复到独立工作副本，校验路径、大小、哈希及文件 mtime，再将相关工具指向新副本。需要再现原目录时间时使用 C 源清单内记录值。

CTO 当前应维持 **BLOCKED**。审批前需要确认旧独立演示与历史测试入口的维护方和使用状态，明确退役或安排按索引迁移。还需要由具有管理员权限的会话完成精确目录树的全局句柄枚举，并在审批窗口复核进程。C 盘实际释放 **0 B**。本轮未启动仿真或提交 Git。


# W2.70.5 W2.60 源数据释放预检

**状态：BLOCKED。** 正式 GitHub 检出的 W2.60 历史读取已能独立访问 D 盘，已确认的评分及续跑入口具备写入隔离。冻结历史工具仍有旧目录依赖，Windows 全局句柄尚未确认。CTO 暂不应批准释放。实测释放 **0 B**。

范围仅为 `C:\Users\moyingjun\Documents\ChatGPT\robotics_patrol_simulation\artifacts\w2_60_patrol_manager\runs`。正式开发使用现有 GitHub 治理分支，HEAD 与本地 `origin/main` 均为 `e17b792`。保留既有工作区改动。未启动 Gazebo、ROS 或 Nav2，未移动或删除源、档案或恢复副本，未修改历史文件、ACL、Owner 或继承，未建立联接，未提交 Git。

## 路径依赖

| 入口 | 分类 | 实际解析、读写及处置 |
| --- | --- | --- |
| 正式 `modules/mission_manager/tools/score_w260.py` | READ / OUTPUT | 输入读取 summary、checkpoint、journal。新增 `--run-id` 定位到 D 盘。保留显式 `--run` 供单独取证。JSON 目标解析绝对路径后排除输入、归档、运行目录和工作副本，以独占新建写入独立输出。 |
| 正式 `modules/mission_manager/ready/run_w260_live.sh` | WRITE / OUTPUT | 旧版从正式 `runs` 和 W2.57 回落中直接选择续跑目录，随后创建日志、视觉和状态。现在续跑仅解析已恢复的独立 working-copy，检查路径祖先、文件链接与检查点。新运行继续使用正式模块的独立运行输出目录，重复或已归档 ID 在启动仿真前拒绝。 |
| 正式 `modules/mission_manager/web/server_w260.py` | READ / DISPLAY / WRITE / OUTPUT | `/api/runs`、`/api/run`、日志与库存通过同一解析入口读取。历史文件通过只读 `/api/run/artifact`，约束到归档 run 并检查扩展名和大小。续跑 POST 先确认工作副本再启动；库存刷新输出位于工作台 state，读取的原文件保持原位。 |
| 正式当前工作台 `backend/serve_session.py`、`backend/round_session.py` 与 `modules/workbench_runtime/history_view.py` | READ / DISPLAY / OUTPUT | 前者读取本身会话启动器归档与 task manifest，后者从旧 Web 任务的 `missions` 下读取。按代码路径均无需旧 C 盘 W2.60 runs；各自的数据契约继续独立。 |
| 正式 `modules/stop_evidence_tools`、`control_checks`、`simulation_standby`、`workbench_runtime/control_binding.py` | READ / WRITE / OUTPUT | 复核了扫描命中的 W260 启动、只读取证和控制入口。正式入口使用传入路径、正式模块临时运行目录或各自证据目录。运行参数可由外部调用者提供，未把这些取证或启动脚本用于档案原件。 |
| 冻结 W2.60 原 `web/server_w260.py`、`ready/run_w260_live.sh` 及 `r1_scratch/run_{pause,resume,vision}_test.py` | READ / DISPLAY / WRITE / OUTPUT | `W260 / 'runs'` 及 WSL C 盘绝对路径仍在使用。原启动器续跑会向旧运行写入检查点、日志和轨迹；原工具保持冻结。 |
| 冻结 W2.61 `web/server.py` 与 W2.62 兼容流程 | READ / DISPLAY / OUTPUT | W2.61 的 W2.60 发现函数拼接 `W260 / 'runs'` 读取证据；W2.62 记录也依赖旧中断检查点，新尝试写到 W2.61 运行空间。旧输入迁移尚未接入。 |
| 冻结 W2.63 `offline_tests.py` | READ / RESTORE | `DEFAULT_MANAGER` 指向旧工程，测试拼接 `W260 / 'runs' / old_name` 读六项证据，随后才复制到 scratch。旧输入仍必需。 |
| 冻结 W2.64 `tools/build_fixtures.py` | READ / RESTORE / OUTPUT | 四个 W2.60 输入硬编码旧目录；读取后复制到 fixture 输出并写 PROVENANCE、INDEX。未重跑或改写。 |
| 论文取证索引、项目证据表、W2.60-R1 原报告 | DISPLAY / READ | 多数地址指向源目录之外的源码、原报告和 `r1_scratch/run_evidence.json`，可继续读取。W2.60-R1 原报告仍引导进入 `runs/<run_id>`，论文需用本报告的 D 盘逻辑入口核对原始评分或图片。 |
| W2.70.3/4 清单、恢复计划与 `tools/New-EvidenceWorkspace.ps1` | RESTORE / DISPLAY | 清单保留 C 盘原始路径作为取证坐标。W2.70.4 已交付的逐文件逻辑映射和工作副本继续可用。通用恢复脚本的原白名单用于其他档案，本轮未改变。 |
| 私有 Agent 配置、临时命令与未登记外部消费者 | UNKNOWN | 项目、工作区脚本和相关文档的文本扫描已完成。外部动态参数、私有配置与未登记消费者无法由仓库文本证明。 |

调查同时核对直接路径、运行 ID、`W260` 等别名的拼接、目录发现逻辑、命令行参数及输出分支。历史复制树中同名脚本的示例和校验清单保留。这里的“正式”指现有 GitHub 检出。

## 兼容性变更与用法

新增 `modules/mission_manager/tools/history_paths.py`，统一解释 **38 个 run_id**。其中 `w260_20261122_131116_web047f` 直接解析到 `D:\robotics_patrol_archive\w2_60\w260_20261122_131116_web047f`，其余读取 `D:\robotics_patrol_archive\legacy_runs_20261203\w2_60_patrol_manager\runs`。包括五条 `w260r1_*` 记录。WSL 使用相应 `/mnt/d`。没有重新复制复用的 1,168 份文件。

同一模块下修改 `tools/score_w260.py`、`ready/run_w260_live.sh`、`web/server_w260.py`。保留测试 `test_w260_history_paths.py` 与更新的 `modules/mission_manager/tools/test_w260_offline.py`。业务导航、主动观测、冻住的生产资产和现有治理记录未改。

```powershell
python -B modules/mission_manager/tools/history_paths.py read w260_20261122_131116_web047f
python -B modules/mission_manager/tools/score_w260.py --run-id w260_20261122_131116_web047f
```

需要 JSON 时，加 `--json <独立 output 中尚不存在的文件路径>`。将解析出的 D 盘目录用于查阅历史。旧工作台 HTTP 读取采用 `/api/run?id=<run_id>` 和 `/api/run/artifact?id=<run_id>&file=<运行内相对路径>`。新仿真的运行输出与历史证据分开。

## 离线验收与写入隔离

| 检查 | 结果 |
| --- | --- |
| 两个物理来源、索引 | 逐一与原清单一级目录集合核对，38/38 一致。Windows 两处均读通，WSL 解析验证通过。 |
| JSON、历史报告及图片 | 本机临时 HTTP 服务对 `w260_20261122_130307_web92cc` 和复用 run 均返回任务结果，`patrol/summary.json`、`evaluation.json` 成功解析，归档 JPG 确认为 JPEG。越界相对路径返回 404。本轮是实际归档的本机 HTTP 验证，未启动机器人栈。 |
| 归档评分 | 正式评分器按 run_id 直读复用归档，**14/14**、退出 0。JSON 位于 `D:\毕业设计_治理恢复点\W2.70.1\W260-copy-restore-b2d7f054a2\output\manager_evaluation_w2705_8da5539c0c9647d88a077abd5fd65b07.json`。 |
| 归档写入拒绝 | 正式评分器直接使用归档内 JSON 目标，入口拒绝并退出 2。正式 launcher 以复用归档 run ID 作为新运行与以不存在的独立副本续跑，两项在仿真启动前均退出 6。D 盘评分后再次全量比对无差异。 |
| 工作副本允许写入 | 从 W2.70.4 的 `working-copy` 解析任务检查点，实际在对应 run 内独占新建测试文件、读回并移除本次探针。未改副本的既有历史文件。WSL 执行同一续跑目录校验器，返回工作副本。 |
| 正式回归 | 路径隔离单元测试通过；既有管理器回归 30 项、138 个断言全部通过。Bash 语法和局部 Git diff 检查通过。 |

以上验证证明改动后的工具实施写入隔离。磁盘归档没有通过更改权限来模拟只读。冻结的旧脚本直接执行、通用编辑器或任意路径参数的外部工具不受正式入口保护。

## 数据与空间

| 项目 | 当前核验 |
| --- | --- |
| C 源 | 34,153 文件、288 目录（含根），4,403,021,775 逻辑字节。按 W2.70.3 清单核对路径集合、类型、逐文件 SHA256 和文件及目录 mtime，差异 0。未发现重解析点，文件均为单链接。 |
| D 两处合并 | 规范归档 32,985 个文件，复用归档 1,168 个文件。合并 34,153 文件、288 目录，缺失、额外路径、SHA256、文件 mtime 差异均为 0。评分后再次全量核对。 |
| C 预计可释放 | 使用 Win32 `FileStandardInfo.AllocationSize` 对 34,153 个单链接文件实测 **4,465,917,024 B（约 4.159 GiB）**。目录、NTFS 元数据、回收站与整卷后台变化不纳入该估计。 |
| 进程 | Windows CIM 和 Ubuntu WSL 的当时采样未见 W2.60 启动器、评分器、巡检节点或旧 fixture 构建运行。Ubuntu 的 `/proc/*/fd` 未见匹配旧目录的文件句柄。 |
| Windows 句柄 | 对全部源文件用只读、无共享打开探测均成功，未发现与其冲突的读写共享句柄。Windows `openfiles` 的本地对象跟踪未启用，远程枚举返回拒绝访问。目录和仅查询元数据的句柄仍未排除，不能用共享探测替代全局句柄枚举。 |

## 回退和审批条件

现阶段回退只涉及本报告列出的正式兼容性代码，原 C 树仍在。未来若经独立授权释放后发现遗漏，从 W2.70.4 已验证的逐文件映射恢复到独立可写位置，按清单重新核对路径、文件字节和 mtime，再让受影响工具使用明确的输入路径。目录权限继续继承恢复目的地配置。档案原件作为恢复输入，现有独立恢复副本保留供复核。

释放前仍需确认冻结的 W2.61、W2.63、W2.64 及旧 W2.60 入口的使用方已改用正式入口，或由 CTO 明确确认退役。论文原始证据入口须完成迁移登记。获得可覆盖 Windows 目录和文件句柄的核查后，在独立审批窗口重新确认占用与活动进程。当前 **BLOCKED**，只提交预检证据。


# W2.70.3-G：W2.60 Patrol Manager 最终源数据释放审批包与执行回执

**最终状态：`SOURCE_RELEASED`（2026-12-07T12:36:35Z 获 CTO 明确批准后执行完成）**  
**本批实际删除目录**：仅 `C:\Users\moyingjun\Documents\ChatGPT\robotics_patrol_simulation\artifacts\w2_60_patrol_manager\runs`（34,153 文件 / 288 目录 / 0 重解析点；父目录 `w2_60_patrol_manager/` 及 11 项历史源码/报告完好保留）  
**本批 C 盘实际净回收空间**：**`4,228,644,864 B`（3.938 GiB）**（C 盘可用由 `28,674,633,728 B` 升至 **`32,903,278,592 B` / `30.644 GiB`**；D 盘 `145,626,001,408 B` 零变化）。  
**删后脱离 C 盘实测**：`history_paths.py read` 解析至 `D:\robotics_patrol_archive\w2_60\w260_20261122_131116_web047f`，`score_w260.py --run-id` 返回 **`14/14 checks passed`**。

---

## 1. 唯一允许释放的 C 盘目录与资产规模

| 要素 | 实测核验值（2026-12-07T12:30Z 增量复核） |
| --- | --- |
| 唯一允许释放的 C 盘源目录（严禁删除父目录 `w2_60_patrol_manager/`） | `C:\Users\moyingjun\Documents\ChatGPT\robotics_patrol_simulation\artifacts\w2_60_patrol_manager\runs` |
| 资产规模 | **34,153 个普通文件 / 288 个目录（含根）/ 0 重解析点** |
| 逻辑字节 / 预计释放（NTFS 单链接分配） | `4,403,021,775 B`（4.101 GiB） / **`4,465,917,024 B`（4.159 GiB）** |
| D 盘规范归档位置（两处物理源，零重复） | 主归档：`D:\robotics_patrol_archive\legacy_runs_20261203\w2_60_patrol_manager\runs`（32,985 文件）<br>复用归档：`D:\robotics_patrol_archive\w2_60\w260_20261122_131116_web047f`（1,168 文件） |
| D 盘独立恢复位置 | `D:\毕业设计_治理恢复点\W2.70.1\W260-copy-restore-b2d7f054a2\working-copy`（独立输出：`...\output`） |
| 配套清单与报告 | [W260_MANIFEST.jsonl](W260_MANIFEST.jsonl)、[W260_COPY_SHA256SUMS](W260_COPY_SHA256SUMS)、[W260_COPY_REPORT.md](W260_COPY_REPORT.md)、[W260_RESTORE_TEST.md](W260_RESTORE_TEST.md) |

---

## 2. 技术门禁复核结果（全部 PASS）

| 门禁 | 状态 | 2026-12-07 实测依据 |
| --- | --- | --- |
| D 盘规范归档 | **`ARCHIVE_COPY_VERIFIED`** | `verify --mode incremental --check-extra`（含 `--reuse-prefix`）：**34,153 / 34,153 PASS**（复用 1,168），0 缺失/漂移/额外文件 |
| 独立恢复副本 | **`RESTORE_VERIFIED`** | `verify --mode incremental --check-extra`：**34,153 / 34,153 PASS**，0 缺失/漂移/额外文件；历史评分器 14/14 |
| C 盘源数据完整 | **`SOURCE_INTACT`** | `verify --mode incremental --check-extra`：**34,153 / 34,153 PASS**，0 重解析点，0 缺失/漂移/额外文件 |
| 正式仓库引用 | **`MIGRATED`** | 全仓扫描 0 个正式代码依赖 C 盘 `w2_60_patrol_manager/runs`（`history_paths.py` 指向 D 盘规范归档） |
| 管理员 Handle 核查 | **`HANDLE_VERIFIED`** | 2026-12-06T10:28:07Z 真实管理员会话 `is_admin=true`，`D:\Tools\handle64.exe` v5.0 微软签名 `Valid`，`raw_W260_20261206T102807Z.txt` = `No matching handles found.` |
| 机器可读 Gate | **`BLOCKED`（仅因 7 项 `UNKNOWN`）** | [RELEASE_GATE_W260.json](RELEASE_GATE_W260.json)：`archive_verified=true`、`restore_verified=true`、`global_handles_verified=true`、`unknown_consumer_count=7` |

---

## 3. 7 项历史消费者退役待批清单（均保留历史源码与证据）

详见 [CTO_RETIREMENT_APPROVAL.md](CTO_RETIREMENT_APPROVAL.md) 与 [CONSUMER_REGISTRY.md](CONSUMER_REGISTRY.md)：
- **建议批复 `RETIRED`（6 项，永久保留源码与证据，停止在 C 盘旧 `runs/` 执行）**：
  - `U-01`：冻结 W2.60 原 `web/server_w260.py` 与 `ready/run_w260_live.sh`（正式仓已有 `history_paths.py`、`server_w260.py`、`run_w260_live.sh`）
  - `U-02`：冻结 W2.61 `web/server.py` 与 W2.64 `demo.py`（正式工作台已替代）
  - `U-03`：冻结 W2.62 兼容续跑流程（正式 `working-copy` 续跑已替代）
  - `U-07`：冻结 W2.63 `offline_tests.py`（停止直读 C 盘；未来按需复跑时改读 D 盘索引）
  - `U-08`：冻结 W2.64 `tools/build_fixtures.py`（已有夹具保留；未来重建改读 D 盘索引）
  - `U-09`：冻结 W2.60-R1 `r1_scratch/run_{pause,resume,vision}_test.py`（原报告与 5 条 `w260r1_*` 运行全在 D 盘归档）
- **建议登记 `UNSUPPORTED_BY_POLICY / EXTERNAL_USAGE_UNKNOWN` 并由 CTO 接受残余风险（1 项，不标为 `RETIRED`、不声称已证明外部调用不存在）**：
  - `U-11`：外部 Agent 或未登记私有脚本（W2.60 范围）。

---

## 4. 释放前后验证命令与重解析点保护规则

### 释放前检查（严格限定 `runs` 目录、禁止触碰父目录与跟随重解析点）
```powershell
cd C:\Users\moyingjun\Documents\ChatGPT\robotics_patrol_simulation_github
Get-PSDrive C,D | Select-Object Name,Used,Free
python -B tools/archive_migration.py verify `
  --manifest docs/governance/W2.70.3/W260_MANIFEST.jsonl `
  --root C:\Users\moyingjun\Documents\ChatGPT\robotics_patrol_simulation\artifacts\w2_60_patrol_manager\runs `
  --mode incremental --check-extra
```
- **重解析点保护规则**：删除脚本必须校验根路径精确等于白名单 `...\w2_60_patrol_manager\runs`、本身非重解析点，并采用 `lstat()` 非穿透自底向上删除（遇到任何重解析点只报错停止或仅解除链接，严禁穿透），保留父目录 `w2_60_patrol_manager/` 下 `W2.60-R1_REPORT.md`、`r1_scratch/`、`src/`、`web/` 等全部历史文件。

### 释放后验证
```powershell
Get-PSDrive C,D | Select-Object Name,Used,Free
python -B modules/mission_manager/tools/history_paths.py read w260_20261122_131116_web047f
python -B modules/mission_manager/tools/score_w260.py --run-id w260_20261122_131116_web047f
```
- 预期 C 盘可用空间由当前 `26.75 GiB`（`28,717,502,464 B`）净增约 **`4.16 GiB`** 至约 **`30.9 GiB`**，且正式评分器在 C 盘 `runs` 不存在时仍返回 **14/14**。

---

## 5. 无损恢复回退方案

严禁向 D 盘规范归档写入；任意时间可执行以下单条命令将全部 34,153 文件无损还原至独立空目录：
```powershell
python -B tools/archive_migration.py restore `
  --manifest docs/governance/W2.70.3/W260_MANIFEST.jsonl `
  --archive-root D:\robotics_patrol_archive\legacy_runs_20261203\w2_60_patrol_manager\runs `
  --reuse-prefix w260_20261122_131116_web047f=D:\robotics_patrol_archive\w2_60\w260_20261122_131116_web047f `
  --working-copy D:\毕业设计_治理恢复点\W2.70.1\W260-restore-on-demand\working-copy `
  --output-dir D:\毕业设计_治理恢复点\W2.70.1\W260-restore-on-demand\output `
  --execute
```

---

## 6. 剩余风险与 CTO 最终批复入口

- **剩余风险**：
  1. `U-11` 未登记外部私有脚本或历史 Agent 命令若硬编码 C 盘旧 `runs/` 路径将在释放后失效（可通过 D 盘 `history_paths.py` 或 `restore` 缓解）。
  2. 冻结旧树中的 `U-01/02/03/07/08/09` 脚本若被手工直接调用将找不到旧 `runs/`，应改用正式仓入口或独立恢复副本。
- **CTO 批复入口**：若批准 **「`U-01/02/03/07/08/09` 退役 + `U-11` 登记 `UNSUPPORTED_BY_POLICY / EXTERNAL_USAGE_UNKNOWN` 并接受残余风险 + 释放 C 盘 `w2_60_patrol_manager\runs`」**，回复确认即可立即生成 `RELEASE_READY` 并完成最后一批释放。

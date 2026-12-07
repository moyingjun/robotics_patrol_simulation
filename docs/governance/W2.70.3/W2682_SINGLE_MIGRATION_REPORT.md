# W2.70.3-B：W2.68.2 single 历史资产真实迁移与独立恢复验收报告

**整体结论：`COMPLETE`（针对本轮归档复制、全量校验、独立恢复、路径映射与写入隔离目标）；C 盘源数据释放门禁：`BLOCKED`（本轮按授权边界实际释放 `0 B`，C 盘原件 `SOURCE_INTACT`）。**

本轮继续沿用唯一正式工作目录 `C:\Users\moyingjun\Documents\ChatGPT\robotics_patrol_simulation_github`（分支 `governance/w2.70`，HEAD `e17b792`，暂存区为空）与统一迁移工具 [archive_migration.py](../../../tools/archive_migration.py)。未新建任何工程副本、未删除 C 盘原件、未修改任何归档 ACL、未启动 Gazebo/ROS 2/Nav2、未执行 Git 提交或推送。

---

## 1. 验收总表

| 验收项 | 状态 | 实测依据 |
| --- | --- | --- |
| 原始资产盘点 | **PASS** | `w2_68_2_single` 4,470 物理文件（10,382,923,321 B，663 目录，6 条 WSL 符号链接）；6 个共享物理目标 863 文件（555,536,961 B）。 |
| 链接及别名映射 | **PASS** | `w2_68_2_single` 6 条符号链接 + `w2_68_2_final` 6 条别名共 12 条逻辑入口，均无环路，唯一指向 `w2_68_2_round_lifecycle` 下 6 个物理目录，已固化为 [W2682_PATH_MAP.json](W2682_PATH_MAP.json)。 |
| 报告写入隔离 | **PASS** | 修复正式 [report_handoff.py](../../../modules/reporting/host/report_handoff.py)：阻断向只读规范归档写 `out` 或 `collector_fallback`，支持 `--expected-dest` 校验迁移后历史运行；新增回归用例通过。 |
| 真实复制 | **ARCHIVE_COPY_VERIFIED** | 4,470 文件复制到 `D:\毕业设计_归档\w2_68_2_single`，6 个共享物理目标 863 文件一次性复制到 `D:\毕业设计_归档\w2_68_2_round_lifecycle_shared`（零重复）；全量 SHA256 核验 5,333 / 5,333 PASS。 |
| 独立恢复 | **RESTORE_VERIFIED** | 恢复至 `D:\毕业设计_治理恢复点\W2.70.1\W2682-single-copy-restore\{working-copy,working-copy-shared}` 并全量 SHA256 复核 5,333 / 5,333 PASS；在 `working-copy` 内重建 6 条相对 WSL 符号链接仅指向 `working-copy-shared`（零依赖 C 盘与 D 盘归档）。 |
| 消费者兼容 | **PASS** | 6 条链接、6 条别名映射、3 份历史报告、9 份关键 JSON、408 张真实图像、正常报告输出（`COMPLETE`）及 fallback 输出均在脱离 C 盘条件下实测通过。 |
| 归档写入阻断 | **PASS** | 实测向 D 盘规范归档输出被拒（退出码 1、0 文件创建）；模拟 Collector 失败时 fallback 写入独立 `output/`；测试前后 D 盘归档文件集合、大小与 `mtime_ns` 零变化。 |
| C 盘源数据完整 | **SOURCE_INTACT** | 迁移后复核 C 盘 `w2_68_2_single`（4,470 文件 + 6 条已知重解析点）：缺失/漂移/额外文件均为 0；C 盘实际释放 **0 B**。 |
| Git 工作区保护 | **PASS** | 保持 `governance/w2.70` / `e17b792`，保留既有未提交治理改动，暂存区为空；Ubuntu WSL 全量离线回归 **46 / 46 PASS**。 |

---

## 2. 原始资产规模与路径映射

### 2.1 物理资产组成

| 资产范围 | 源路径（C 盘） | 规范归档目标（D 盘） | 文件数 | 逻辑字节 | 重解析点 |
| --- | --- | --- | ---: | ---: | ---: |
| W2.68.2 single 本体 | `C:\Users\moyingjun\Documents\ChatGPT\毕业设计\artifacts\w2_68_2_single` | `D:\毕业设计_归档\w2_68_2_single` | 4,470 | 10,382,923,321 | 6（跳过不穿透） |
| 6 个共享物理目标（一次复制） | `C:\Users\moyingjun\Documents\ChatGPT\毕业设计\artifacts\w2_68_2_round_lifecycle\artifacts\w2_67_22\{runs,reports}\<run_id>` | `D:\毕业设计_归档\w2_68_2_round_lifecycle_shared` | 863 | 555,536,961 | 0 |
| **合计（零重复复制）** | — | — | **5,333** | **10,938,460,282** | **6（映射保留）** |

### 2.2 六条 WSL 符号链接与六条别名映射

经 Ubuntu WSL 实测核验（详见 [W2682_PATH_MAP.json](W2682_PATH_MAP.json)）：
- `w2_68_2_single` 下 6 条 WSL 符号链接与 `w2_68_2_final` 下 6 条别名，均分别指向 `w2_68_2_round_lifecycle/artifacts/w2_67_22/{runs,reports}/<run_id>` 中的 3 个运行（`w26717b_20261203T131914_f1f4446c`、`w26717b_20261203T132455_11764ce1`、`w26717b_20261203T132928_5ac71ec4`）和 3 份报告。
- 无链接环路（`any_loop=false`），全部目标存在（`all_targets_exist=true`）。
- D 盘归档阶段仅将 6 个唯一物理目标复制一次至 `D:\毕业设计_归档\w2_68_2_round_lifecycle_shared`；独立恢复阶段将其恢复到 `working-copy-shared`，并在 `working-copy/artifacts/w2_67_22/{runs,reports}/<run_id>` 下用相对 WSL 符号链接（`../../../../working-copy-shared/...`）重建逻辑入口，完全不指向 C 盘或 D 盘规范归档。

---

## 3. 报告写入隔离修复（最小修复）

针对 [report_handoff.py](../../../modules/reporting/host/report_handoff.py) 实施最小范围加固（不重构报告系统、不触碰 W2.69.2 导航逻辑）：
1. **只读规范归档防护**：识别 `D:\毕业设计_归档`、`D:\robotics_patrol_archive`（含 `/mnt/d/...` 及 `REPORT_HANDOFF_READONLY_ROOTS`），`out` 或 `fallback_out` 指向受保护归档时直接拒绝并报错退出；`out` 缺失时明确报错。
2. **Fallback 重定向**：当归档本身位于只读规范归档内且 Collector 失败时，严禁写入 `archive/collector_fallback`，自动将兜底简报重定向至独立的 `out/<run_id>/collector_fallback/`（或显式 `--fallback-out`）。
3. **历史迁移 `dest` 校验**：新增可选参数 `--expected-dest`，允许历史消费者在不修改原始 `launcher_result.json` 的前提下，按 [W2682_PATH_MAP.json](W2682_PATH_MAP.json) 中登记的原 `dest` 完成身份核对。
4. **工具边界补强**：修复 [archive_migration.py](../../../tools/archive_migration.py) 在 Windows `verify --check-extra` 下把清单内已知 WSL 重解析点误报为额外文件的边界问题。

回归验证：在 [test_collector_handoff.py](../../../test_collector_handoff.py) 新增 `test_protected_archive_blocks_writes_and_redirects_fallback`，Ubuntu 24.04 WSL 运行 `python3 -B -m unittest discover` **46 / 46 项全部通过**。

---

## 4. 真实复制、独立恢复与 SHA256 证据

### 4.1 真实复制与全量校验（`ARCHIVE_COPY_VERIFIED`）

- `D:\毕业设计_归档\w2_68_2_single`：`verify --mode full --check-extra` **4,470 / 4,470 PASS**，跳过 6 条重解析点，缺失/大小/哈希/mtime/额外文件均为 `0`。
- `D:\毕业设计_归档\w2_68_2_round_lifecycle_shared`：`verify --mode full --check-extra` **863 / 863 PASS**，缺失/大小/哈希/mtime/额外文件均为 `0`。
- 配套清单：[W2682_COPY_SHA256SUMS](W2682_COPY_SHA256SUMS)（5,333 条，`957,301 B`，SHA256：`118681a30599b10bcfc190992cd2d7815d547988ffbb5325793c522fbdb0469a`）。

### 4.2 独立恢复与全量校验（`RESTORE_VERIFIED`）

- `working-copy`（4,470 文件）：`restore --execute` 自动完成恢复后全量 SHA256 核验（`output/restore-verify.json`：**4,470 / 4,470 PASS**）。
- `working-copy-shared`（863 文件）：`restore --execute` 自动完成恢复后全量 SHA256 核验（`output/shared_restore_meta/restore-verify.json`：**863 / 863 PASS**）。
- 配套清单：[W2682_RESTORE_SHA256SUMS](W2682_RESTORE_SHA256SUMS)（5,333 条，`938,868 B`，SHA256：`a5cc419a5ea253d614072b9cd6e04d8e55c1f6ad86f963a25172bfd3d637bec3`）。

### 4.3 消费者与写入隔离实测（12 项全通过）

详见机器可读证据 `D:\毕业设计_治理恢复点\W2.70.1\W2682-single-copy-restore\output\consumer-verify.json`：
- 6 条内部相对 WSL 符号链接全部解析在恢复作业内（零 C 盘/D 盘归档引用）；6 条 `w2_68_2_final` 别名全部映射有效。
- 通过恢复副本成功读取 **3 份历史报告**、**9 份关键 JSON** 并校验 **408 张真实图像**（JPEG/PNG 文件头）。
- `report_handoff.py` 针对 D 盘规范归档运行 `w26717b_20261203T131914_f1f4446c`：
  - 目标指向 D 盘归档 `_blocked_probe_out` → **被阻断**（退出码 1，0 文件创建）。
  - 正常输出至 `output/handoff_normal_test/` → **退出码 0，`report_zh.md` 生成（`COMPLETE`）**。
  - 模拟 Collector 失败 → **兜底简报写入 `output/handoff_fallback_test/<run_id>/collector_fallback/report_zh.md`**，D 盘归档内 `collector_fallback/` 不存在。
- `working-copy` 写入探针 `.w270_wc_probe.tmp` 可写且未穿透至 D 盘归档；测试前后 D 盘规范归档全部文件集合、大小与 `mtime_ns` **零变化**。

---

## 5. 容量变化与 C 盘源数据完整性

| 采样节点 | C 盘可用字节 | D 盘可用字节 | 说明 |
| --- | ---: | ---: | --- |
| 迁移前 | 11,644,059,648 | 167,539,216,384 | C 源未动 |
| 真实复制完成后 | 11,617,075,200 | 156,578,254,848 | D 盘归档净增 **10,960,961,536 B**（本体 + 6 共享目标） |
| 独立恢复完成后 | 11,642,466,304 | 145,618,874,368 | D 盘恢复副本净增 **10,959,380,480 B**；C 盘实际释放 **0 B** |

- C 盘 `w2_68_2_single` 迁移后复核：`4,470` 文件 + `6` 条已知重解析点，缺失/大小/哈希/mtime/额外文件均为 `0`（**`SOURCE_INTACT`**）。

---

## 6. 剩余阻断与回退方案

- **源数据释放门禁（`output/release-gate.json` = `BLOCKED`）**：归档与恢复均通过，但冻结旧入口（`w2_68_2_single` 与 `w2_68_2_final` 外部使用者）仍含 `UNKNOWN` 消费者，且当前非管理员 Windows 会话未完成全局句柄核查。获批释放 `w2_68_2_single` 后预计可回收 C 盘 **10,390,835,920 B（9.677 GiB）**（6 个共享目标仍留在 `w2_68_2_round_lifecycle`，不折入本批回收）。
- **回退方法**：当前 C 盘原件未动，正式仓库仅修改 `modules/reporting/host/report_handoff.py`、`tools/archive_migration.py` 与测试文件，可单文件回退；未来释放后可按 `W2682_SINGLE_MANIFEST.jsonl` 与 `W2682_SHARED_TARGETS_MANIFEST.jsonl` 通过 `archive_migration.py restore` 无损还原。

# W2.67-17-B 真实归档复制与独立恢复验收报告

**状态：`ARCHIVE_COPY_VERIFIED + RESTORE_VERIFIED`，源数据释放门禁：`BLOCKED`（C 盘实际释放 `0 B`）。**

本轮严格复用正式工程 `C:\Users\moyingjun\Documents\ChatGPT\robotics_patrol_simulation_github`（分支 `governance/w2.70`，HEAD `e17b792`）与统一迁移工具 [archive_migration.py](../../../tools/archive_migration.py)，完成 W2.67-17-B 历史运行的真实 D 盘归档复制、全量逐文件 SHA256 核验、独立恢复副本全量复核、历史预览消费者兼容与写入隔离验收，以及 Release Gate 评估。未删除任何 C 盘原件、未修改任何归档 ACL、未启动 Gazebo/ROS 2/Nav2、未执行 Git 提交或推送。

---

## 1. 原始资产基线（实测核验）

以 [W26717B_MANIFEST.jsonl](W26717B_MANIFEST.jsonl) 为基线重新执行 `archive_migration.py preflight`：

| 项目 | 实测值 |
| --- | --- |
| C 盘源目录 | `C:\Users\moyingjun\Documents\ChatGPT\robotics_patrol_simulation\artifacts\w2_67_17_b\integration\runs` |
| D 盘规范归档目标 | `D:\robotics_patrol_archive\legacy_runs_20261203\w2_67_17_b\runs`（复制前不存在） |
| 独立恢复工作副本 | `D:\毕业设计_治理恢复点\W2.70.1\W26717B-copy-restore\working-copy` |
| 独立输出目录 | `D:\毕业设计_治理恢复点\W2.70.1\W26717B-copy-restore\output` |
| 文件数 / 目录数（含根） | **72,922 个普通文件 / 171 个目录**（13 个运行目录） |
| 逻辑字节 / 单链接实测分配字节 | **7,003,231,051 B**（6.522 GiB） / **7,121,714,560 B**（6.633 GiB） |
| 重解析点 / 符号链接 | **0** |
| 目标冲突 / 可复用归档 | D 盘 6 处同名 run `deliverables` 均 `same=0, source_only=6218`，不可替代原件；可复用文件 `0` |
| 复制前源树核验 | `preflight` 返回 `READY`（72,922 文件，缺失 0、大小/mtime 漂移 0） |

---

## 2. 实际归档结果与容量采样

使用 `archive_migration.py copy --execute` 执行独占新建复制（边复制边做逐文件字节数与 SHA256 实时核验）：

- 复制状态：**`COPIED`**，实际复制 **72,922 / 72,922** 个文件，跳过重解析点 `0`，覆盖 `171` 个目录。
- 映射清单：`D:\毕业设计_治理恢复点\W2.70.1\W26717B-copy-restore\output\archive-path-map.jsonl`。
- 配套 SHA256 清单：[W267_COPY_SHA256SUMS](W267_COPY_SHA256SUMS)（72,922 条，`9,092,927 B`，文件 SHA256：`fcf3c8ca20241ece4cd255433ff71d04e6ff82097dd2a6a1ae880971120ccf4d`），同时备份于独立 output 目录。

| 采样节点 | C 盘可用字节 | D 盘可用字节 | 说明 |
| --- | ---: | ---: | --- |
| 复制前 | 12,017,303,552 | 182,004,834,304 | C 源原件未动 |
| 真实复制完成后 | 11,787,055,104 | 174,757,806,080 | D 盘净增分配 **7,247,028,224 B**（含目录元数据与 path-map） |
| 独立恢复完成后 | 11,763,466,240 | 167,548,313,600 | D 盘恢复副本净增 **7,209,492,480 B**；C 盘实际释放 **0 B** |

---

## 3. 全量 SHA256 验证

### 3.1 D 盘规范归档复核（实测通过）

执行 `archive_migration.py verify --mode full --check-extra`：

- 状态：**`PASS`**
- 核验文件数：**72,922 / 72,922**（全量重新计算 SHA256）
- 缺失：`0` ｜ 大小不一致：`0` ｜ SHA256 不一致：`0` ｜ `mtime_ns` 漂移：`0` ｜ 意外重解析点：`0` ｜ 额外文件：`0`
- 目录数核对：C 源 `171` = D 规范归档 `171` = 恢复副本 `171`。

### 3.2 C 盘原始源数据复核（实测通过）

迁移与恢复完成后对 C 盘原始源目录执行 `verify --mode incremental --check-extra`，确认源树无任何改动或新增文件。

---

## 4. 独立恢复结果（实测通过）

执行 `archive_migration.py restore --execute`，将全部 72,922 个文件从 D 盘规范归档恢复到独立空目录 `D:\毕业设计_治理恢复点\W2.70.1\W26717B-copy-restore\working-copy`（严格位于归档根之外），并自动执行恢复后全量 SHA256 与额外文件核验：

- 状态：**`RESTORE_VERIFIED`**
- 恢复文件数：**72,922 / 72,922**，目录数：**171 / 171**
- 恢复后全量复核（`output/restore-verify.json`）：`status=PASS`，`hashed_files=72922`，缺失/大小/哈希/mtime/重解析点/额外文件均为 **0**。
- 恢复副本完全来自 D 盘规范归档，不依赖 C 盘原始目录，且保留在恢复点供 CTO 复核。

---

## 5. 历史消费者兼容性与写入隔离（实测通过）

### 5.1 正式预览入口改造与验证

- 源码确认正式仓库中的 [preview.py](../../../modules/obstacles_and_voice/tools/preview.py) 此前硬编码指向仓库内不存在的 `patrol_integration/integration/runs/w26717b_20261201T112450_b0b366de`。
- 本轮将其改为优先读取 `W26717B_ARCHIVE_RUN`，默认自动解析 D 盘规范归档 `D:\robotics_patrol_archive\legacy_runs_20261203\w2_67_17_b\runs\w26717b_20261201T112450_b0b366de`（WSL 下对应 `/mnt/d/...`），彻底脱离 C 盘旧路径。
- 实测加载 `preview.py`（结果保存于 `output/consumer-verify.json`）：
  - 解析路径：`D:\robotics_patrol_archive\legacy_runs_20261203\w2_67_17_b\runs\w26717b_20261201T112450_b0b366de`（`uses_d_archive_only=true`）。
  - 4 份关键 JSON（`map.json`、`control/patrol_status.json`、`telemetry/latest.json`、`telemetry/map.json`）全部成功解析（`map_version=sha256:a260b3827beefb83`、`has_pose=true`）。
  - 预览目录包含 **8,455 张图像素材**与 **1 份报告**（`base.list_reports` 正常列出）。
  - `fake_actuation`（`spawn` 与 `remove`）实测纯内存状态切换成功。

### 5.2 归档写入隔离验证

- `preview.py` 加载与 `fake_actuation` 执行前后，对比 D 盘目标 run 目录的全部文件集合与逐文件 `mtime_ns`：**0 新增、0 修改、0 时间戳漂移**（`archive_zero_writes_verified=true`）。
- 在独立 `working-copy` 内创建临时探针文件 `.w270_write_probe.tmp`，确认 D 盘规范归档内未出现该文件，随后移除探针（`working_copy_probe_isolated=true`）。
- 所有验证报告、path-map、release-gate 均写入独立 `output/`，未污染源树、规范归档或工作副本。

### 5.3 消费者分类台账

| 消费者 | 分类 | 状态与处置 |
| --- | --- | --- |
| 正式 `modules/obstacles_and_voice/tools/preview.py` | ACTIVE（离线验收） | **已脱离 C 盘**，默认直读 D 盘规范归档，支持 `W26717B_ARCHIVE_RUN`，零写入。 |
| 冻结 `robotics_patrol_simulation/artifacts/w2_67_19/tools/preview.py` | READ_ONLY / UNKNOWN | 冻结旧树内仍硬编码相对路径 `../w2_67_17_b/integration/runs/...`；已有正式替代入口，外部是否仍直接执行待 CTO 确认退役。 |
| 冻结 `w2_67_17_b` 原启动器（`run_w267_17_b.sh` / Workbench） | UNKNOWN | 写入型历史启动器，不应指向归档原件；需由 CTO 确认退役，如需复现仅使用独立 `working-copy`。 |
| 未登记外部脚本 / 历史 Agent 调用 | UNKNOWN | 无法仅凭仓库静态扫描排除，按治理规则不得直接标为 RETIRED。 |

---

## 6. 迁移工具异常处理与回归测试

在 [archive_migration.py](../../../tools/archive_migration.py) 补充：
1. 复制与恢复期间的流式实时大小/SHA256 核验（源变化或损坏即中止并清理半成品）。
2. `release-gate` 新增 `--unknown-consumers` 参数，存在任何 UNKNOWN 消费者时强制 `consumers_closed=false`、`decision=BLOCKED`。

在 [test_archive_migration.py](../../../test_archive_migration.py) 覆盖全部 8 类异常场景（中断续传 `--resume`、目标哈希冲突、复制期间源文件变化、重解析点/符号链接防穿透、重复迁移拒覆盖、归档损坏导致恢复失败、Manifest 漂移检测、UNKNOWN 消费者阻断释放）。

- Ubuntu 24.04 WSL 全量离线回归：`python3 -B -m unittest discover` — **45/45 项全部通过**（含 8 项迁移工具测试、1 项 W2.60 路径隔离测试及全部 36 项既有正式离线回归）。

---

## 7. C 盘释放门禁（Release Gate）与回退方法

执行 `archive_migration.py release-gate`（输出位于 `D:\毕业设计_治理恢复点\W2.70.1\W26717B-copy-restore\output\release-gate.json`）：

- `archive_verified`: `true`
- `restore_verified`: `true`
- `consumers_closed`: `false`（`unknown_consumer_count: 1`，冻结 W2.67-19/W2.67-17-B 外部调用方待 CTO 确认退役）
- `global_handles_verified`: `false`（当前 Windows 非管理员令牌，未完成全局句柄枚举）
- **决策：`BLOCKED`**（本轮 C 盘实际释放 **0 B**，预计获批释放后可回收 **7,121,714,560 B / 6.633 GiB**）。

### 回退方法

- **当前阶段**：C 盘原始目录 `w2_67_17_b/integration/runs` 保持原位未动；正式仓库仅更新 `modules/obstacles_and_voice/tools/preview.py` 的路径解析，可随时单文件回退。
- **未来释放后回退**：使用 `archive_migration.py restore --manifest docs/governance/W2.70.3/W26717B_MANIFEST.jsonl --archive-root D:\robotics_patrol_archive\legacy_runs_20261203\w2_67_17_b\runs --working-copy <空目录> --output-dir <独立输出> --execute` 即可按 72,922 条 SHA256 清单无损还原。

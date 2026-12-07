# W2.67-17-B 第一批 C 盘源数据释放最终审批包与执行回执

**最终状态：`SOURCE_RELEASED`（2026-12-06T10:59:57Z 获 CTO 明确批准后执行完成）**  
**本批实际删除目录**：仅 `C:\Users\moyingjun\Documents\ChatGPT\robotics_patrol_simulation\artifacts\w2_67_17_b\integration\runs`（72,922 文件 / 171 目录）  
**本批 C 盘实际净回收空间**：**`7,104,835,584 B`（6.617 GiB）**（C 盘可用空间由 `11,389,763,584 B` 升至 `18,494,599,168 B`；D 盘可用空间 `145,616,097,280 B` 保持 0 字节变化）。

---

## 一、资产范围与归档/恢复核验基线

| 要素 | 实测核验值 |
| --- | --- |
| 目标 C 盘源目录（严格限定，禁止删除父目录） | `C:\Users\moyingjun\Documents\ChatGPT\robotics_patrol_simulation\artifacts\w2_67_17_b\integration\runs` |
| D 盘规范归档目录（只读） | `D:\robotics_patrol_archive\legacy_runs_20261203\w2_67_17_b\runs` |
| D 盘独立恢复副本（可写） | `D:\毕业设计_治理恢复点\W2.70.1\W26717B-copy-restore\working-copy` |
| 规模（实测） | **72,922 个普通文件 / 171 个目录 / 0 重解析点** |
| 逻辑字节 / 预计释放（NTFS 单链接分配） | `7,003,231,051 B`（6.522 GiB） / **`7,121,714,560 B`（6.633 GiB）** |
| 归档与恢复证据 | [W267_COPY_RESTORE_REPORT.md](W267_COPY_RESTORE_REPORT.md)、[W267_COPY_SHA256SUMS](W267_COPY_SHA256SUMS)（SHA256：`fcf3c8ca20241ece4cd255433ff71d04e6ff82097dd2a6a1ae880971120ccf4d`）、`ARCHIVE_COPY_VERIFIED`、`RESTORE_VERIFIED`、`SOURCE_INTACT` |
| 正式消费者迁移证据 | 正式 `modules/obstacles_and_voice/tools/preview.py` 默认直读 D 盘归档并实测只读通过（零写入）；全仓扫描 C 盘引用为 `0` |
| 管理员全局句柄核查 | **`HANDLE_VERIFIED`（0 占用）**：2026-12-06T10:28:07Z，`is_admin=true`，`D:\Tools\handle64.exe` v5.0 微软签名 `Valid`，原始输出 `raw_W26717B_20261206T102807Z.txt` = `No matching handles found.` |
| CTO 退役与残余风险接受 | `U-04` = **`RETIRED`**；`U-05` = **`RETIRED`**；`U-12` = **`UNSUPPORTED_BY_POLICY / EXTERNAL_USAGE_UNKNOWN`**（CTO 已明确接受残余风险，不声称已证明外部调用不存在） |
| 机器可读 Release Gate | [RELEASE_GATE_W26717B.json](RELEASE_GATE_W26717B.json) → **`decision = RELEASE_READY`**，退出码 `0` |

---

## 二、删除前必须按序执行的只读复核命令

### 1. 最终源数据完整性复核（确认 C 盘原件无变化）
```powershell
cd C:\Users\moyingjun\Documents\ChatGPT\robotics_patrol_simulation_github
python -B tools/archive_migration.py verify `
  --manifest docs/governance/W2.70.3/W26717B_MANIFEST.jsonl `
  --root C:\Users\moyingjun\Documents\ChatGPT\robotics_patrol_simulation\artifacts\w2_67_17_b\integration\runs `
  --mode incremental --check-extra
```
> 必须返回 `status = PASS`、`checked_files = 72922`、`missing_count = 0`、`extra_files_count = 0`。

### 2. D 盘规范归档完整性复核
```powershell
python -B tools/archive_migration.py verify `
  --manifest docs/governance/W2.70.3/W26717B_MANIFEST.jsonl `
  --root D:\robotics_patrol_archive\legacy_runs_20261203\w2_67_17_b\runs `
  --mode incremental --check-extra
```

### 3. 独立恢复副本完整性复核
```powershell
python -B tools/archive_migration.py verify `
  --manifest docs/governance/W2.70.3/W26717B_MANIFEST.jsonl `
  --root D:\毕业设计_治理恢复点\W2.70.1\W26717B-copy-restore\working-copy `
  --mode incremental --check-extra
```

### 4. 删除前路径边界与重解析点检查（严禁触碰父目录或跟随链接）
```powershell
$target = 'C:\Users\moyingjun\Documents\ChatGPT\robotics_patrol_simulation\artifacts\w2_67_17_b\integration\runs'
$item = Get-Item -LiteralPath $target -Force
if ($item.Attributes -band [IO.FileAttributes]::ReparsePoint) { throw 'Target is a reparse point!' }
$reparses = Get-ChildItem -LiteralPath $target -Recurse -Force | Where-Object { $_.Attributes -band [IO.FileAttributes]::ReparsePoint }
Write-Output ("Target=" + $item.FullName + " ReparseCount=" + @($reparses).Count)
```
> 必须输出 `ReparseCount=0`，且路径精确等于 `...\w2_67_17_b\integration\runs`。删除时仅删除该 `runs` 目录本身，保留其父目录 `integration/` 下的历史源码与脚本。

---

## 三、删除后 C 盘容量核验命令

删除前后分别执行：
```powershell
Get-PSDrive C,D | Select-Object Name,Used,Free
```
- 预期 C 盘可用空间净增约 **`6.63 GiB`**（`~7.12 GB`），D 盘规范归档空间与文件内容保持不变。

---

## 四、必要时从 D 盘无损恢复操作说明

如释放后任意时间需要恢复 W2.67-17-B 历史运行数据（**严禁直接写入 D 盘归档**）：
```powershell
cd C:\Users\moyingjun\Documents\ChatGPT\robotics_patrol_simulation_github
python -B tools/archive_migration.py restore `
  --manifest docs/governance/W2.70.3/W26717B_MANIFEST.jsonl `
  --archive-root D:\robotics_patrol_archive\legacy_runs_20261203\w2_67_17_b\runs `
  --working-copy D:\毕业设计_治理恢复点\W2.70.1\W26717B-restore-on-demand\working-copy `
  --output-dir D:\毕业设计_治理恢复点\W2.70.1\W26717B-restore-on-demand\output `
  --execute
```
工具将逐文件核对 72,922 个文件的大小、SHA256 与 `mtime_ns`，输出 `RESTORE_VERIFIED` 后即可通过 `W26717B_ARCHIVE_RUN` 或独立工作副本使用。

---

## 五、CTO 最终删除授权与执行回执

- **授权记录**：2026-12-06 获 CTO 明确批准执行 W2.67-17-B C 盘 `runs` 目录释放。
- **删前双端复核**：C 盘源目录 `72,922 / 72,922 PASS`（0 缺失/漂移/重解析点/额外文件）；D 盘规范归档 `72,922 / 72,922 PASS`。
- **删除结果**：`DELETED_OK = True`，`PARENT_INTACT = True`（父目录 `integration/` 下 10 项历史源码/脚本全部完好保留）。
- **删后验证**：
  - C 盘可用空间：`11,389,763,584 B` → **`18,494,599,168 B`**，实测净回收 **`7,104,835,584 B`（6.617 GiB）**。
  - D 盘可用空间：`145,616,097,280 B` → `145,616,097,280 B`（归档零变化）。
  - 正式 `modules/obstacles_and_voice/tools/preview.py` 在 `c_runs_exists = false` 条件下实测通过（直读 D 盘归档 `map_version = sha256:a260b3827beefb83`、`reports_count = 1`、`fake_actuation_ok = true`）。
- **最终状态**：**`SOURCE_RELEASED`**。

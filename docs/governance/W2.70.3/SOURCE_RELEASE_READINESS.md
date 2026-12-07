# W2.70.3-C 三批历史资产 C 盘源数据释放就绪度与 Dry-Run 审批清单

**总状态：全部三批核心历史资产（W2.67-17-B、W2.68.2 single、W2.60 Patrol Manager）均已完成 D 盘归档、独立恢复、管理员句柄核查与 C 盘源数据释放（`ALL_THREE_BATCHES_SOURCE_RELEASED`），累计实测回收 C 盘 `21,691,797,504 B`（`20.202 GiB`），C 盘当前可用 `30.644 GiB`。**

**累计实际释放 C 盘空间：`21,691,797,504 B`（20.202 GiB）。**

---

## 一、三批分项 Release Gate 状态（全部收口）

| 批次 | 归档校验 | 独立恢复 | C 源状态 | 正式消费者 | 冻结/外部 `UNKNOWN` | Windows 全局句柄 | Gate / 释放结论 | 机器可读 Gate |
| --- | --- | --- | --- | --- | ---: | --- | --- | --- |
| **W2.60 Patrol Manager** | `ARCHIVE_COPY_VERIFIED` | `RESTORE_VERIFIED` | **`SOURCE_RELEASED`** | 全部 `MIGRATED` | **0（U-01/02/03/07/08/09 RETIRED；U-11 停止支持且 CTO 风险已接受）** | **`HANDLE_VERIFIED`** | **`SOURCE_RELEASED`（实测释放 3.938 GiB）** | [RELEASE_GATE_W260.json](RELEASE_GATE_W260.json) |
| **W2.67-17-B** | `ARCHIVE_COPY_VERIFIED` | `RESTORE_VERIFIED` | **`SOURCE_RELEASED`** | 全部 `MIGRATED` | **0（U-04/U-05 RETIRED；U-12 停止支持且 CTO 风险已接受）** | **`HANDLE_VERIFIED`** | **`SOURCE_RELEASED`（实测释放 6.617 GiB）** | [RELEASE_GATE_W26717B.json](RELEASE_GATE_W26717B.json) |
| **W2.68.2 single** | `ARCHIVE_COPY_VERIFIED` | `RESTORE_VERIFIED` | **`SOURCE_RELEASED`** | 全部 `MIGRATED` | **0（U-06 RETIRED；U-10 独立确认；U-13 停止支持且 CTO 风险已接受）** | **`HANDLE_VERIFIED`** | **`SOURCE_RELEASED`（实测释放 9.647 GiB）** | [RELEASE_GATE_W2682_SINGLE.json](RELEASE_GATE_W2682_SINGLE.json) |

---

## 二、Windows 全局句柄核查证据（`HANDLE_VERIFIED`）

- **核查时间**：`2026-12-06T10:28:07Z`（真实管理员 PowerShell 实测）
- **当前账号 / SID**：`DESKTOP-RD9NAQV\moyingjun` / `S-1-5-21-3162733739-1133066296-2429435761-1002`
- **管理员提升状态**：`is_admin = true`（真实提升令牌）
- **Sysinternals Handle 核验**：`D:\Tools\handle64.exe`（v5.0，微软数字签名 `Valid`）；三批原始输出文件（`raw_{W260,W26717B,W2682_SINGLE}_20261206T102807Z.txt`）均逐字为 `No matching handles found.`
- **结论**：三批 C 盘源目录全局句柄核查均为 **`HANDLE_VERIFIED`（0 占用）**；三批当前仅因 `UNKNOWN` 消费者待 CTO 确认退役维持 **`RELEASE_BLOCKED`**。W2.67-17-B 第一批释放审批包已备齐，见 [W2.70.3-D_REPORT.md](W2.70.3-D_REPORT.md)。

**管理员会话解锁命令（获真实管理员令牌并安装 Sysinternals `handle64.exe` 后执行，只读）：**
```powershell
handle64.exe -accepteula -nobanner "w2_60_patrol_manager\runs"
handle64.exe -accepteula -nobanner "w2_67_17_b\integration\runs"
handle64.exe -accepteula -nobanner "w2_68_2_single"
```

---

## 三、源数据释放 Dry-Run 审批清单（严禁本轮执行删除）

当前卷级空间采样（2026-12-06T10:02:27Z）：C 盘可用 **`11,632,271,360 B`**（10.83 GiB），D 盘可用 **`145,617,666,048 B`**（135.62 GiB）。

### 批次 1：W2.60 Patrol Manager

- **准确 C 盘源路径**：`C:\Users\moyingjun\Documents\ChatGPT\robotics_patrol_simulation\artifacts\w2_60_patrol_manager\runs`
- **规模**：`34,153` 文件、`288` 目录、`0` 重解析点、逻辑字节 `4,403,021,775 B`
- **NTFS 实测单链接分配量（预计释放）**：**`4,465,917,024 B`（4.159 GiB）**
- **对应 D 盘规范归档**：
  - 主归档：`D:\robotics_patrol_archive\legacy_runs_20261203\w2_60_patrol_manager\runs`（32,985 文件）
  - 复用归档：`D:\robotics_patrol_archive\w2_60\w260_20261122_131116_web047f`（1,168 文件）
- **独立恢复命令**：
  ```powershell
  python -B tools/archive_migration.py restore `
    --manifest docs/governance/W2.70.3/W260_MANIFEST.jsonl `
    --archive-root D:\robotics_patrol_archive\legacy_runs_20261203\w2_60_patrol_manager\runs `
    --reuse-prefix w260_20261122_131116_web047f=D:\robotics_patrol_archive\w2_60\w260_20261122_131116_web047f `
    --working-copy <独立空目录> --output-dir <独立输出> --execute
  ```
- **释放前阻断条件**：CTO 书面确认 [CONSUMER_REGISTRY.md](CONSUMER_REGISTRY.md) 中 W2.60 的 7 项 `UNKNOWN` 冻结旧入口退役 + 管理员会话全局句柄核查返回 0 占用。

### 批次 2：W2.67-17-B

- **准确 C 盘源路径**：`C:\Users\moyingjun\Documents\ChatGPT\robotics_patrol_simulation\artifacts\w2_67_17_b\integration\runs`
- **规模**：`72,922` 文件、`171` 目录、`0` 重解析点、逻辑字节 `7,003,231,051 B`
- **NTFS 实测单链接分配量（预计释放）**：**`7,121,714,560 B`（6.633 GiB）**
- **对应 D 盘规范归档**：`D:\robotics_patrol_archive\legacy_runs_20261203\w2_67_17_b\runs`（72,922 文件，[W267_COPY_SHA256SUMS](W267_COPY_SHA256SUMS)）
- **独立恢复命令**：
  ```powershell
  python -B tools/archive_migration.py restore `
    --manifest docs/governance/W2.70.3/W26717B_MANIFEST.jsonl `
    --archive-root D:\robotics_patrol_archive\legacy_runs_20261203\w2_67_17_b\runs `
    --working-copy <独立空目录> --output-dir <独立输出> --execute
  ```
- **释放前阻断条件**：CTO 书面确认 W2.67-17-B 的 3 项 `UNKNOWN` 冻结旧入口退役 + 管理员会话全局句柄核查返回 0 占用。

### 批次 3：W2.68.2 single

- **准确 C 盘源路径**：`C:\Users\moyingjun\Documents\ChatGPT\毕业设计\artifacts\w2_68_2_single`
- **规模**：`4,470` 物理文件、`663` 目录、`6` 条 WSL 符号链接（目标在 `w2_68_2_round_lifecycle`，**严禁随本批删除，删除时禁止跟随重解析点**）、逻辑字节 `10,382,923,321 B`
- **NTFS 实测单链接分配量（预计释放）**：**`10,390,835,920 B`（9.677 GiB）**
- **对应 D 盘规范归档**：
  - 本体：`D:\毕业设计_归档\w2_68_2_single`（4,470 文件）
  - 6 个共享物理目标：`D:\毕业设计_归档\w2_68_2_round_lifecycle_shared`（863 文件，[W2682_COPY_SHA256SUMS](W2682_COPY_SHA256SUMS)）
- **独立恢复命令**：
  ```powershell
  python -B tools/archive_migration.py restore `
    --manifest docs/governance/W2.70.3/W2682_SINGLE_MANIFEST.jsonl `
    --archive-root D:\毕业设计_归档\w2_68_2_single `
    --working-copy <独立空目录> --output-dir <独立输出> --execute
  ```
  （共享目标另按 `W2682_SHARED_TARGETS_MANIFEST.jsonl` 恢复至同级 `working-copy-shared` 并按 [W2682_PATH_MAP.json](W2682_PATH_MAP.json) 建立内部相对链接。）
- **释放前阻断条件**：CTO 书面确认 W2.68.2 single 的 3 项 `UNKNOWN` 冻结旧入口退役 + 管理员会话全局句柄核查返回 0 占用 + 删除脚本明确验证不跟随 6 条 WSL 符号链接。

### 汇总预计回收空间（全部获批后）

| 批次 | 预计释放（NTFS 分配字节） | 预计释放（GiB） | 当前实际释放 |
| --- | ---: | ---: | ---: |
| W2.60 Patrol Manager | 4,465,917,024 | 4.159 | 0 B |
| W2.67-17-B | 7,121,714,560 | 6.633 | 0 B |
| W2.68.2 single | 10,390,835,920 | 9.677 | 0 B |
| **三批合计** | **21,978,467,504** | **20.469** | **0 B** |

（若三批全部获批释放，C 盘可用空间预计由当前 `10.83 GiB` 提升至约 **`31.30 GiB`**。）

---

## 四、失败回退方案

1. **审批窗口前/执行中发现占用或异常**：立即中止对应批次释放，保留 C 盘原件与 D 盘归档，不得强制解锁或结束未知进程。
2. **未来释放后发现遗漏消费者**：严禁在 D 盘规范归档内直接写入或修改；按上节对应批次的 `archive_migration.py restore` 命令将所需数据无损恢复到独立空目录 `working-copy` 并校验全量 SHA256，再将消费者指向新副本。

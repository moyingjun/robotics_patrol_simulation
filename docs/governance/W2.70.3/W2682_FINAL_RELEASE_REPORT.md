# W2.70.3-F：W2.68.2 single 最终源数据释放执行报告

**最终结论：`SOURCE_RELEASED`**（2026-12-07T10:18:05Z 获 CTO 明确授权并在全部门禁 PASS 后执行完成）

---

## 1. 释放范围与安全边界

- **唯一释放 C 盘源目录**：`C:\Users\moyingjun\Documents\ChatGPT\毕业设计\artifacts\w2_68_2_single`
- **实际删除计数**：`4,470` 个普通文件、`663` 个物理目录、**仅解除 `6` 条 WSL 符号链接本身（不穿透目标）**。
- **特别保护核验**：
  - `w2_68_2_round_lifecycle` 下 6 个共享物理目标：**100% 完好保留（863 / 863 文件）**。
  - `w2_68_2_final` 下 6 条别名：**6 / 6 仍正常解析**（且实测确认 `w2_68_2_final` 对 `w2_68_2_single` 源码/配置引用为 0）。
  - D 盘规范归档、独立恢复副本及其他 W2 历史目录：零修改、零删除。

---

## 2. CTO 决策与 Release Gate

- **`U-06`**：旧 `w2_68_2_single` 入口正式 **`RETIRED`**（历史源码与证据永久保留在 D 盘规范归档）。
- **`U-10`**：经路径映射（[W2682_PATH_MAP.json](W2682_PATH_MAP.json)）与全目录扫描实测确认 `w2_68_2_final` 6 条别名不依赖 `w2_68_2_single` 本体（引用计数 `0`），登记为 **`CONFIRMED_INDEPENDENT`**。
- **`U-13`**：登记为 **`UNSUPPORTED_BY_POLICY / EXTERNAL_USAGE_UNKNOWN`**（不声称已证明外部调用不存在，CTO 已明确接受残余风险）。
- **管理员 Handle 核查**：沿用 2026-12-06T10:28:07Z 真实管理员会话（`is_admin=true`）`D:\Tools\handle64.exe` v5.0（微软签名 `Valid`）原始证据 `raw_W2682_SINGLE_20261206T102807Z.txt` = `No matching handles found.`（**`HANDLE_VERIFIED`**）。
- **机器可读 Gate**：[RELEASE_GATE_W2682_SINGLE.json](RELEASE_GATE_W2682_SINGLE.json) 全部 5 项为 `true`，退出码 `0`，`decision = RELEASE_READY`。

---

## 3. 删前双端全量 SHA256 与删后验收

| 检查项 | 结果 | 实测数据 |
| --- | --- | --- |
| 删前 C 盘源树全量 SHA256 | **PASS** | 4,470 / 4,470，跳过 6 条已知重解析点，0 缺失/漂移/额外文件 |
| 删前 D 盘本体归档全量 SHA256 | **PASS** | `D:\毕业设计_归档\w2_68_2_single`：4,470 / 4,470，0 缺失/漂移/额外文件 |
| 删前 D 盘 6 共享目标全量 SHA256 | **PASS** | `D:\毕业设计_归档\w2_68_2_round_lifecycle_shared`：863 / 863，0 缺失/漂移/额外文件 |
| 非穿透安全删除 | **PASS** | `source_exists_after_delete = false`，解除 6 条符号链接未穿透，`all_6_shared_targets_intact = true`（863 文件） |
| 删后 `w2_68_2_final` 6 条别名解析 | **PASS** | Ubuntu WSL 实测 `final_6_aliases_all_resolve = true` |
| 删后 D 盘归档与恢复副本校验 | **PASS** | `D:\毕业设计_归档\w2_68_2_single`（4,470/4,470 PASS）与 `working-copy`（4,470/4,470 PASS） |
| 删后 `report_handoff.py` 正常与 fallback | **PASS** | 脱离 C 盘实测：正常报告（`COMPLETE`）与 fallback 均写入独立 `output/post_release_verify/`，D 盘归档零写入 |

---

## 4. 删除前后 C/D 盘空间变化

| 采样节点 | C 盘可用字节 | D 盘可用字节 |
| --- | ---: | ---: |
| 删除前（2026-12-07T10:16Z） | 18,809,929,728（17.518 GiB） | 145,626,038,272（135.625 GiB） |
| 删除后（2026-12-07T10:18Z） | **29,168,246,784（27.165 GiB）** | 145,626,038,272（135.625 GiB） |
| **本批实际净回收 / 变化** | **+10,358,317,056 B（+9.647 GiB）** | **0 B** |

---

## 5. 历史资产永久保存位置与剩余风险

- **D 盘本体规范归档**：`D:\毕业设计_归档\w2_68_2_single`（4,470 文件）
- **D 盘共享物理目标归档**：`D:\毕业设计_归档\w2_68_2_round_lifecycle_shared`（863 文件）
- **D 盘独立恢复副本**：`D:\毕业设计_治理恢复点\W2.70.1\W2682-single-copy-restore\{working-copy,working-copy-shared}`
- **SHA256 清单**：[W2682_COPY_SHA256SUMS](W2682_COPY_SHA256SUMS)、[W2682_RESTORE_SHA256SUMS](W2682_RESTORE_SHA256SUMS)、[W2682_PATH_MAP.json](W2682_PATH_MAP.json)
- **剩余未处理风险**：`U-13` 未登记外部私有脚本或历史 Agent 命令若硬编码原 C 盘路径将无法访问（已按 CTO 决策停止支持并接受残余风险；需要时可随时从 D 盘归档无损恢复至独立 `working-copy`）。

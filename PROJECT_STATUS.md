# 项目状态与路线图

GitHub `main` 以 W2.68.3 重组后的正式实现为基础，包含附近通道恢复与视觉开销改进。Gitee `master` 对应发布镜像。工作台、巡检、识别、STOP、归档和轮次切换的入口见 [项目地图](ARCHITECTURE.md)。本轮只做治理与结构回归，实际运行结论沿用对应发布证据。

W2.69.1 主动观测和 W2.69.2 可靠性收尾均为待集成候选。候选、证据和冻结边界见 [W2.70 治理记录](docs/governance/W2.70.md)。以下事项在治理验收后重新排期。

1. 将 W2.69.2 按变更清单评审后集成。
2. 调查 A1 相机 `raw=0`。
3. 实测备用观察 `NO_GAIN`。
4. 实测备用观察 STOP。
5. 实测 S6 导航恢复 PAUSE。
6. 实测连续停滞时近旁恢复次数上限。
7. 优化 F8 对 STOP/PAUSE 中断的分类。
8. 推进主动观测和导航恢复专项改进。


## W2.70 治理收尾与 W2.71 架构重构启动状态

- **W2.70 历史资产迁移阶段已收尾**：三批核心历史资产 **W2.67-17-B**（`6.617 GiB`）、**W2.68.2 single**（`9.647 GiB`）与 **W2.60 Patrol Manager**（`3.938 GiB`）全部完成 D 盘归档、独立恢复、管理员句柄核查（`HANDLE_VERIFIED`）与 C 盘源释放（`SOURCE_RELEASED`），累计实测回收 **`20.202 GiB`**，C 盘可用空间恢复至 **`30.644 GiB`**；13 项历史消费者全部收口。本地 `main` 与 `origin/main` 均为 `e17b792`，治理改动留在 `governance/w2.70` 工作树，Ubuntu WSL 离线回归 **47 / 47 PASS**。
- **W2.71-01（P0+P1）与 W2.71-02（P2 首批）已完成**：W2.71-01 收敛 17 个零差异重复文件（净减 3,879 行 / 176.6 KB，17/17 shim 校验已补齐）；W2.71-02 完成 143 处 `sys.path` 全量 AST 盘点、确立仓库根命名空间包 ADR、清零 `backend/` 的 `sys.path` 修改、迁移首批 7 处导入点（含 `formal_preview_context.py` 动态加载）并建立 `tools/check_import_architecture.py` 增量棘轮门禁（`sys.path ≤ 139`、0 循环依赖）。Ubuntu WSL 全量离线回归 **54 / 54 PASS**。详见 [W2.71-02 报告](docs/governance/W2.71-02_IMPORT_ARCHITECTURE_REPORT.md)。
- **W2.71-03 核心运行架构收敛已完成（治理阶段收官）**：锁定 **13 个核心业务模块**的唯一正式实现与调用链，正式启动链零历史候选目录依赖，32 个核心文件 SHA256 基线、选型报告、测试报告（54/54 WSL 离线回归 + 导入棘轮门禁 + 启停脚本语法全通过）与明确暂缓的非关键技术债清单详见 [docs/governance/W2.71-03/](docs/governance/W2.71-03/CORE_ARCHITECTURE.md)。
## 2026-12-08：治理合入 `main`、W2.69.2 选择性集成与真实仿真验收

- **第一步（治理成果固化与远端 CI）— PASS**：
  - `governance/w2.70` 经全量 diff 审查后提交（`dd28195`）并快进合入 `main`；修复 SHA-256 仓库检出（`443d551`）与 `ubuntu-24.04` 离线依赖（`a398dd3`），GitHub Actions `Offline regression` 远端 CI 全绿通过（Run `47913445871`）。
- **第二步（W2.69.2 选择性集成）— PASS（OFFLINE 83/83 + W2.60 30/30）**：
  - 按唯一模块所有者选择性集成 F5 观察失败分类/锚点重定位/12+ 证据字段（`patrol_worker.py`、`w2691/*`、`w2692_anchor.py`）、F6 近旁恢复次数限制（`patrol_engine.py` `NEARBY_RECOVERY_LIMIT=2`）、F8 统一指标（`modules/reporting/host/w2692_metrics.py`）以及共享状态遥测 `activity` / `nearby_used`（`patrol_backend.py`，保留 `map_navigation_admission()`）。
  - 定位并修复 A1 相机 `raw=0` 根因（图像时刻 TF 竞争）：新增 6 帧环形缓冲 + 有界墙钟等待 `_pose_map_wait()` + `raw_diag` 诊断计数（不放宽图像时刻 TF 精度）。
  - 导入架构门禁 PASS（`sys_path_count=139/139`、`backend_sys_path_count=0`、0 循环依赖）；WSL 全量单测 **83 / 83 PASS**，`test_w260_offline.py` **30 / 30（138 checks）PASS**。
- **第三步（真实 Gazebo / ROS 2 / Nav2 单实例仿真验收）— 3 轮有效实跑（0 残留进程）**：
  - **Run 1（S6 + A1 `raw=0` 修复，`w26717b_20261207T204456_10895e69`）— LIVE PASS**：`obs_A1` 首轮 `frames=139` / `raw_saved=17` / `tf_miss=0`；`obs_A2` 遇障触发 `NEARBY_ESCAPE` → `STATION_NAVIGATION (attempt=2)` 期间 `PAUSE`（`pause_ready=True`）→ `RESUME` 后完成 `obs_A2` / `obs_B1`（均含备用观测）并返航 `HOME`，F8 结论 `COMPLETE`（`12/12` 货位判定）。
  - **Run 2（备用观察窗 `STOP`，`w26717b_20261207T205150_9f4107a8`）— LIVE PASS**：`obs_A1` 首轮 `raw_saved=17` / `tf_miss=0`；`obs_A2` 切入 `BACKUP_OBSERVATION` 时触发 `STOP`，终态 `STOPPED`，回执 `termination_reason=STOPPED`，已得 `6/8` 货位证据无覆盖。
  - **Run 3（持续遮挡备用边界，`w26717b_20261207T205826_e2e17a47`）— LIVE PARTIAL（预算边界与 F8 分类验证通过）**：`obs_A2` 主窗 0 标记 → 4 次备用尝试有界终止（`attempts=4`，新确认 `2/4`，2 仍未决，`termination_reason=NAV_UNREACHABLE`），F8 正确判为 `EVIDENCE_INCOMPLETE`（不把 `COMPLETED` 误报为巡检完整）。
- **主动观测最终验收判定**：**有条件通过（READY FOR RELEASE WITH 2 RESIDUAL OFFLINE-ONLY EDGE CASES）**——核心主干（A1 `raw>0`、F5 分类/证据/备用补拍、S4 锚点重定位、S6 导航恢复 PAUSE/RESUME、备用观察 STOP、F8 诚实分类）全部具备 **LIVE** 证据；仅“所有到达备用位均 0 新增的纯 `NO_GAIN` 终态”与“同站连续 2 次以上停滞触发 `NAV_RECOVERY_EXHAUSTED`”目前为 **OFFLINE_VERIFIED**（已在 `test_w2692.py` 覆盖）。


## 2026-12-08：DEMO-DYNAMIC-OBSTACLE-01 动态障碍真实闭环验收（PASS）

- **链路复用与最小化修复（零新增 `sys.path`）**：复用正式仓库 P1–P6 动态障碍实现，补齐移除后 Costmap 恢复追踪（`w268_obstacle.py` `costmap_cleared` / `lethal_cells_after_remove`、`autonomy_gateway.py` 透传）、非有限/越界坐标 fail-closed 校验（`server.py`、`w268_obstacle.py`）与包路径导入兼容（`live_routes.py`）。
- **第一阶段（离线测试）— PASS**：[test_dynamic_obstacle.py](test_dynamic_obstacle.py) **9 / 9 PASS**；`tools/check_import_architecture.py` **PASS**（`sys_path_count=139/139`、0 循环依赖）。
- **第二阶段（单实例 LIVE Gazebo 真实闭环，`w26717b_20261208T005607_916fc55f` / task `b8c3002f471c447788ee3f2fbef2e20d`）— PASS**：
  - P1 地图校验与放置：`check`/`spawn` `[2.316, -0.662]` 均 `ok=true`（Web UI 拖动/选点/删除由 `frontend/session/static/obstacle-controls.js` + `obstacle-drag.mjs` 承接）。
  - P2 Gazebo 实体：`pose_confirmed=true`（`world=[-0.284, -0.662, 0.0]`），移除后 `verified_absent=true`。
  - P3 LiDAR 感知：`lidar_confirmed=true`（`scan_sequence=9810`）。
  - P4 Costmap 更新与恢复：放置前 `costmap_before=0` → 放置后 `costmap_confirmed=true`（`costmap_sequence=10102`, `lethal_cells=13`）→ 移除后 `costmap_cleared=true`（`costmap_cleared_sequence=18385`, `lethal_cells_after_remove=0`）。
  - P5 Nav2 重规划与真实绕行：`leg_02_obs_A2.json` 触发 `route_invalidated`（`2.686 m`, `788116c5...`, 与障碍最近 `0.062 m`）→ `NAV_RECOVERY (DYNAMIC_REPLAN)` → `leg_03_obs_A2.json` 生成新绕行路径（`3.319 m`, `9b64ba84...`, `ok=true`），机器人真实行驶轨迹 129 点实走 `3.462 m`（经过障碍区侧偏 `y∈[0.101, 0.219] m`，与障碍实测最小净距 `0.868 m`），`obstacle_detour.json` 记为 `DETOUR_COMPLETE`。
  - P6 巡检恢复与返航：绕行后完成 `obs_A2`（`obs_A1`/`obs_A2` 各 1 个观测窗无重复，`run_id`/`task_id` 全程一致），安全返回 `HOME`（`HOME_REACHED`），`stop_phase=STOPPED_SETTLED`（`gt_max_displacement_m=0.0`），终态 `COMPLETED`（F8 结论 `COMPLETE`，`8/8` 货位判定），正式报告已自动落盘至 `modules/session_launch/reports/w26717b_20261208T005607_916fc55f/report_zh.md`，`stack_rc=0`，收尾后 WSL 残留进程为 0。


## 2026-12-08：DEMO-CHINESE-REINSPECTION-01 中文智能补检集成与真实仿真验收（PASS）

- **复用与最小化修复（零新增 `sys.path`）**：复用正式仓库 `recheck_intent.py` / `recheck_reasons.py` / `recheck_flow.py` / `autonomy_gateway.py` / `gateway_candidate.py`（`AdmissionWorkbench` Readiness Gate）与 `recheck-panel.js`；仅在 `recheck_intent.py` 扩展中文动词/未解决词表并支持全仓范围筛选（如“检查所有尚未解决的货位”“重新检查存在遮挡的货位”“检查识别异常的货位”），并在 `recheck_flow.py` 补齐包路径导入兼容。未改动动态障碍与 W2.69.2 核心逻辑。
- **第一阶段（离线测试）— PASS**：[test_chinese_reinspection.py](test_chinese_reinspection.py) **11 / 11 PASS**（覆盖泛化原因、精确原因、多原因合并、原因来源缺失拒绝、数量不匹配拒绝、已确认货位逐项跳过、全部跳过 `NO_ACTION` 不派发、Readiness Gate 拒绝、`STOP` 独立阻断、`run_id`/`task_id`/`preview_id` 关联与结果回读）；`tools/check_import_architecture.py` **PASS**（`sys_path_count=139/139`、0 循环依赖）。
- **第二阶段（单实例 LIVE Gazebo 真实闭环，`w26717b_20261208T014407_fc8188a1`）— PASS**：
  - 首轮 `obs_A1` 巡检归档（`source_task_id=1f8dbffa0daa469394554d8c54c1ef61`）后在线验证：
    - 数量不匹配拦截（“补检 A2 货架 2 个未观察的货位”→ `ok=false`, `匹配货位数量不符`）；
    - 全仓泛化筛选预览（“检查所有尚未解决的货位”→ `ok=true`, `targets=12`）；
    - 全跳过拦截（“复核 A1-L1-C1”→ `ok=false`, `status=NO_ACTION`，零规划零派发）；
    - 混合目标预览（“复核 A1-L1-C1 和 A2-L1-C1”→ `A1-L1-C1` `SKIPPED/ALREADY_CONFIRMED`，`A2-L1-C1` `PLANNED`，`preview_id=523a38ac2a6a485dbbd41ba603e98258`，`planner=NAV2`，`length_m=8.167 m`）。
  - Readiness Gate `READY` 下确认提交（`recheck_task_id=36e51e2c558a4769867ab50cc9c61328`，持久化回执 `control/recheck/36e51e2c558a4769867ab50cc9c61328.json`），机器人真实前往 `obs_A2` 完成识别并返回 `HOME`（`COMPLETED`），`GET /api/w2/recheck` 回读 `execution.status=ACKNOWLEDGED`、`result.terminal=COMPLETED`、`A2-L1-C1` 更新为 `OCCUPIED`（`BIN-104`, `marker_id=23`, `yellow`, 实拍照片 `36e51e2c558a4769867ab50cc9c61328_obs_A2_02_016.jpg`），`stack_rc=0`，收尾后 WSL 残留进程为 0。


## 2026-12-08：W2.72-01 Evidence Collector 最终集成与完整连续 LIVE 毕业设计演示（PASS）

- **Collector 集成与最小化补全（零新增 `sys.path`）**：复用正式启动器自动交接链（`run_integrated.sh` → `report_handoff.py` → `evidence.py` + `readable_report.py`），在 `evidence.py` 新增 `_dynamic_obstacle()` 与 `_rechecks()`，在 `readable_report.py` 补齐 `run_id`、10 货物身份与 16 货位识别明细表、`### 动态障碍闭环`、`### 中文智能补检` 并修复跨任务多轮合并时 `UNKNOWN` 误判 `CONFLICT` 的汇总计数缺陷；在 `recheck_flow.py` 持久化回执中记录原始中文指令 `text`。严格保留 `COMPLETE` / `PARTIAL` / `FAILED` / `INCOMPLETE_RECORDS` 四类判定口径。
- **离线集成测试 — PASS**：`test_collector_handoff`（7/7）+ `test_chinese_reinspection`（11/11）共 **18 / 18 PASS**；`tools/check_import_architecture.py` **PASS**（`sys_path_count=139/139`、0 循环依赖）。
- **单实例完整连续 LIVE 演示（`w26717b_20261208T020455_090b3faa`）— PASS（`COMPLETE`）**：
  - **Task 1（`4910d3df9aed4fd7a8344b3815c41298`）**：自动巡检 `obs_A1 → obs_A2 → obs_B1 → HOME`；行进中在 `[2.316, -0.662]` 动态放置 `c6_dynamic_obstacle`（`world=[-0.284, -0.662, 0.0]`）→ Gazebo `pose_confirmed=true` → LiDAR `scan_sequence=10366` → Costmap `0 → 7` 致命格（`seq=10518`）→ Nav2 `DYNAMIC_REPLAN`（`2.686 m → 3.315 m`，实走 `3.424 m`，最小净距 `0.874 m`，`DETOUR_COMPLETE`）→ 移除障碍并确认 `verified_absent=true`、`costmap_cleared=true`（剩余 `0` 致命格，`seq=19145`）→ 返回 `HOME`（`COMPLETED`）。
  - **Task 2（中文补检 `4726e5f2696f437c81a65d4513ff1dc2`，`preview_id=fb907030612e41a89f61470e4be8cd09`）**：指令“复核 A1-L1-C1、B2-L1-C1、B2-L1-C2、B2-L2-C1 和 B2-L2-C2” → 跳过已确认 `A1-L1-C1（ALREADY_CONFIRMED）` → Readiness Gate `READY` → 真实前往 `obs_B2` 完成识别（`B2-L1-C1=BIN-109`, `B2-L2-C2=BIN-110`, `B2-L1-C2/B2-L2-C1=EMPTY`）并返回 `HOME`（`COMPLETED`）。
  - **最终自动报告（`modules/session_launch/reports/w26717b_20261208T020455_090b3faa/report_zh.md`）**：Collector 终态 **`COMPLETE`**（缺失项：无），汇总 **4 个观察位、16 个货位（10 有货 / 6 空置 / 0 未确认）、10 个货物身份（`BIN-101`–`BIN-110`）、动态障碍闭环明细、中文补检明细、4 张同运行实拍照片**，物理停稳确认，收栈后 WSL 残留进程为 0。

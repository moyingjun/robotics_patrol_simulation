# W2.71-02 导入迁移映射、动态加载审计与 W2.71-01 17 项 Shim 核对表

## 一、首批实际迁移清单（7 处导入改造，零生产行为变更）

修改前原文件备份与 SHA256 清单位于 `D:\毕业设计_治理恢复点\W2.71-02-baseline\pre-edit-manifest.json`。

| 文件 | 变更前 | 变更后 | 类型 | 验证结果 |
| --- | --- | --- | --- | --- |
| `backend/round_session.py` (L20) | `sys.path[:0] = [str(HOST), str(HOST.parent / "tools")]` + 短名导入 `acceptance_brief`、`api_proxy` | `from modules.patrol_integration.integration.host.acceptance_brief import ...` 与 `from modules.patrol_integration.integration.tools.api_proxy import Handler as Proxy` | 消除 `sys.path`（生产启动） | **PASS**（54/54 + 跨 `cwd` 子进程） |
| `backend/round_session.py` (L24) | `sys.path.insert(0, str(ROOT / "modules/warehouse_scenarios"))` + 短名导入 `round_stock` | `from modules.warehouse_scenarios.round_stock import validate_edit` | 消除 `sys.path`（生产启动） | **PASS** |
| `backend/serve_session.py` (L18) | 依赖 `round_session` 副作用短名导入 `from round_stock import catalog` | `from modules.warehouse_scenarios.round_stock import catalog as stock_catalog` | 消除隐藏副作用导入 | **PASS** |
| `test_round_stock.py` (L7) | 依赖 `round_session` 副作用短名导入 `from round_stock import ...` | `from modules.warehouse_scenarios.round_stock import ...` | 消除隐藏副作用导入 | **PASS** |
| `test_gt_tail.py` (L6) | `sys.path.insert(0, .../modules/navigation_preview)` | `from modules.navigation_preview.gt_tail import complete_rows, seek_tail` | 消除 `sys.path`（测试） | **PASS** |
| `test_round_brief.py` (L13) | `sys.path.insert(0, .../warehouse_scenarios)` + 短名导入 `acceptance_brief`/`round_scene` | `from modules.patrol_integration.integration.host.acceptance_brief import brief` + `from modules.warehouse_scenarios.round_scene import prepare, preview` | 消除 `sys.path`（测试） | **PASS** |
| `modules/patrol_integration/tools/formal_preview_context.py` (L52) | `importlib.util.spec_from_file_location(_HOST_MODULE_NAME, HOST_CONTEXT_PATH)` | 惰性显式包导入 `importlib.import_module("modules.patrol_integration.integration.host.context")` 并保留 `sys.modules[_HOST_MODULE_NAME]` 兼容别名 | 消除动态文件加载 | **PASS**（同对象身份实测通过） |

---

## 二、6 处核心动态加载逐项调查

| 文件 | 调用方 | 动态加载原因 | `__file__` / `sys.modules` | 处置结果 |
| --- | --- | --- | --- | --- |
| `modules/patrol_integration/integration/host/c5_stage.py` | `c5_arbiter.py`、`w267_16_arbiter.py`（冻结 Arbiter） | 注入 `PHASE_A` 并以 `phase_a_stage` 加载 `stage_a_run.py` | `True` / `False` | **`DEFERRED`**（触及冻结 Arbiter 初始化顺序） |
| `modules/patrol_integration/integration/host/c6_stage.py` | `c5_arbiter.py`、`w267_16_arbiter.py`（冻结 Arbiter） | 同上，加载 `stage_a_run.py` | `True` / `False` | **`DEFERRED`**（触及冻结 Arbiter 初始化顺序） |
| `modules/patrol_integration/integration/host/w267_16_stage.py` | `w267_16_arbiter.py`（冻结 Arbiter） | 同上，加载 `stage_a_run.py` | `True` / `False` | **`DEFERRED`**（触及冻结 Arbiter 初始化顺序） |
| `modules/patrol_integration/integration/host/w267_17_b_stage.py` | `camera_and_voice/host/stage.py`、`reporting/host/w267_17_b_stage.py`、`w267_16_arbiter.py` | 同上，加载 `stage_a_run.py` | `True` / `False` | **`DEFERRED`**（触及冻结 Arbiter 初始化顺序） |
| `modules/patrol_integration/tools/formal_preview_context.py` | `gateway_adapters/tools/preview.py`、`preview_workbench.py` | 避免与 `ros_telemetry/.../context.py` 重名冲突 | `True` / `True` | **`MIGRATED`**（已改为显式包导入 + 同对象别名） |
| `modules/patrol_integration/tools/preview_workbench.py` | 独立离线预览入口（无生产调用方） | 加载 `modules/ros_telemetry/tests/mock_workbench.py` | `True` / `False` | **`DEFERRED`**（待确认独立预览脚本是否随阶段工具退役） |

---

## 三、W2.71-01 五项 `DEFERRED` 收尾评估

| 文件 | 评估结果 | 技术原因 |
| --- | --- | --- |
| `modules/ros_telemetry/integration/host/c5_arbiter.py` | 继续 **`DEFERRED`** | 依赖 `__file__` 定位同级 `ros_telemetry` 阶段路径且关联冻结 Arbiter |
| `modules/ros_telemetry/integration/host/c5_stage.py` | 继续 **`DEFERRED`** | 同上 |
| `modules/ros_telemetry/integration/host/c6_obstacle_agent.py` | 继续 **`DEFERRED`** | 依赖 `__file__` 解析阶段目录 |
| `modules/ros_telemetry/integration/host/c6_stage.py` | 继续 **`DEFERRED`** | 同上 |
| `modules/control_validation/live.py` | 继续 **`DEFERRED`** | 依赖 `__file__` 定位 `control_validation` 独立验收配置与隔离目录 |

---

## 四、W2.71-01 17 项转发 Shim 全量一致性核对（解释 17 vs 15 差异）

**17 与 15 差异根因**：W2.71-01 实际收敛了 **17** 个文件，但上轮 `test_module_ownership.py` 的 `SHIM_PAIRS` 遗漏登记了 `joy_bridge.py`（ROS 2 依赖）与 `readonly12.py`（3 行包装）。**本轮已将两者补齐至 `SHIM_PAIRS`，实现 17 / 17 全量结构校验覆盖。**

| # | 规范所有者（Owner） | 转发路径（Shim） | 结构与薄转发测试 | 运行时符号同对象测试 | 涉及 ROS 2 依赖 |
| ---: | --- | --- | --- | --- | --- |
| 1 | `modules/stop_integration/candidate_8848/backend/src/stop_submission.py` | `modules/stop_probe/stop_submission.py` | **PASS** | **PASS**（兄弟目录） | 否 |
| 2 | `modules/patrol_integration/integration/vendor/ai_task/task_parser.py` | `modules/ros_telemetry/integration/vendor/ai_task/task_parser.py` | **PASS** | **PASS** | 否 |
| 3 | `modules/patrol_integration/integration/vendor/ai_task/task_planner.py` | `modules/ros_telemetry/integration/vendor/ai_task/task_planner.py` | **PASS** | **PASS** | 否 |
| 4 | `modules/patrol_integration/integration/vendor/gamepad/gamepad_actions.py` | `modules/ros_telemetry/integration/vendor/gamepad/gamepad_actions.py` | **PASS** | **PASS** | 否 |
| 5 | `modules/patrol_integration/integration/vendor/gamepad/joy_bridge.py` | `modules/ros_telemetry/integration/vendor/gamepad/joy_bridge.py` | **PASS**（本轮补齐） | **NOT_TESTED**（需 `rclpy`） | 是 |
| 6 | `modules/patrol_integration/integration/vendor/gamepad/usb_status.py` | `modules/ros_telemetry/integration/vendor/gamepad/usb_status.py` | **PASS** | **PASS** | 否 |
| 7 | `modules/patrol_integration/integration/host/driver_c5.py` | `modules/ros_telemetry/integration/host/driver_c5.py` | **PASS** | **PASS** | 否 |
| 8 | `modules/patrol_integration/integration/host/legacy/c6_collector_provisional.py` | `modules/ros_telemetry/integration/host/legacy/c6_collector_provisional.py` | **PASS** | **NOT_TESTED**（需 `rclpy`） | 是 |
| 9 | `modules/workbench_runtime/authorization.py` | `modules/control_validation/authorization.py` | **PASS** | 依赖 `planning`（阶段兄弟） | 否 |
| 10 | `modules/workbench_runtime/console_state.py` | `modules/control_validation/console_state.py` | **PASS** | 依赖 `runtime12`（阶段兄弟） | 否 |
| 11 | `modules/workbench_runtime/motion_recovery.py` | `modules/control_validation/motion_recovery.py` | **PASS** | 依赖阶段兄弟 | 否 |
| 12 | `modules/workbench_runtime/patrol_entry.py` | `modules/control_validation/patrol_entry.py` | **PASS** | 依赖阶段兄弟 | 否 |
| 13 | `modules/workbench_runtime/planner.py` | `modules/control_validation/planner.py` | **PASS** | 依赖阶段兄弟 | 否 |
| 14 | `modules/workbench_runtime/readonly12.py` | `modules/control_validation/readonly12.py` | **PASS**（本轮补齐） | 依赖阶段兄弟 | 否 |
| 15 | `modules/workbench_runtime/stop_budget.py` | `modules/control_validation/stop_budget.py` | **PASS** | 依赖 `runtime12`（阶段兄弟） | 否 |
| 16 | `modules/workbench_runtime/target_monitor.py` | `modules/control_validation/target_monitor.py` | **PASS** | **NOT_TESTED**（需 `nav2_msgs`） | 是 |
| 17 | `modules/workbench_runtime/viewpoints.py` | `modules/control_validation/viewpoints.py` | **PASS** | 依赖阶段兄弟 | 否 |

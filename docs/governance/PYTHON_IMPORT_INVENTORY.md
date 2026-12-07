# W2.71-02 Python `sys.path` 全量 AST 盘点清单（143 处基线 → 139 处剩余）

**扫描口径**：纯 AST 语法树扫描（排除注释、字符串、`packages/` 与 `.git/`），覆盖 `385` 个正式 Python 文件。
- **修改前总数**：`143` 处（`insert`: `135`，`slice_or_aug`: `8`）
- **分类统计**：生产启动 `backend/` `2` 处（已清零）、生产 `modules/` `57` 处、工具 `29` 处、阶段/探针 `38` 处、测试 `17` 处。
- **本轮已迁移（`MIGRATED`）**：`4` 处直接 `sys.path` 修改（另消除 `2` 处隐藏副作用导入与 `1` 处动态加载）。

| 文件路径 | 行号 | 方式 | 使用场景 | 原表达式 | 替代方案 | 状态 |
| --- | ---: | --- | --- | --- | --- | --- |
| `backend/round_session.py` | 20 | `slice_or_aug` | `production_bringup` | `sys.path[:0] = [str(HOST), str(HOST.parent / 'tools')]` | 已改为显式 `modules.*` 包导入 | **MIGRATED** |
| `backend/round_session.py` | 24 | `insert` | `production_bringup` | `sys.path.insert(0, str(ROOT / 'modules/warehouse_scenarios'))` | 已改为显式 `modules.*` 包导入 | **MIGRATED** |
| `modules/camera_and_voice/host/c2_probe_candidate.py` | 23 | `insert` | `production` | `sys.path.insert(0, str(ARTIFACTS / 'simulation_standby'))` | P2 后续批次按模块清理兄弟导入后迁移为 `modules.<pkg>` 显式导入 | **DEFERRED** |
| `modules/camera_and_voice/host/c2_probe_candidate.py` | 24 | `insert` | `production` | `sys.path.insert(0, str(ARTIFACTS / 'map_and_control_ui/src'))` | P2 后续批次按模块清理兄弟导入后迁移为 `modules.<pkg>` 显式导入 | **DEFERRED** |
| `modules/camera_and_voice/host/gateway.py` | 11 | `insert` | `production` | `sys.path.insert(0, str(PREVIOUS / 'host'))` | P2 后续批次按模块清理兄弟导入后迁移为 `modules.<pkg>` 显式导入 | **DEFERRED** |
| `modules/camera_and_voice/tools/preview.py` | 8 | `insert` | `tool` | `sys.path.insert(0, str(ROUND / 'host'))` | P2 后续批次按模块清理兄弟导入后迁移为 `modules.<pkg>` 显式导入 | **DEFERRED** |
| `modules/control_checks/runtime09.py` | 8 | `insert` | `stage_or_probe` | `sys.path.insert(0, str(CLOSEOUT))` | 阶段探针/历史验收脚本暂留，待退役或统一入口 | **RETAINED** |
| `modules/control_checks/runtime09.py` | 10 | `insert` | `stage_or_probe` | `sys.path.insert(0, str(R3 / 'candidate_console'))` | 阶段探针/历史验收脚本暂留，待退役或统一入口 | **RETAINED** |
| `modules/control_validation/runtime12.py` | 7 | `insert` | `stage_or_probe` | `sys.path.insert(0, str(R1))` | 阶段探针/历史验收脚本暂留，待退役或统一入口 | **RETAINED** |
| `modules/gateway_adapters/tools/live_overlay.py` | 24 | `insert` | `tool` | `sys.path.insert(0, str(ROUND / 'host'))` | P2 后续批次按模块清理兄弟导入后迁移为 `modules.<pkg>` 显式导入 | **DEFERRED** |
| `modules/gateway_adapters/tools/preview.py` | 16 | `insert` | `tool` | `sys.path.insert(0, str(BASE / 'tools'))` | P2 后续批次按模块清理兄弟导入后迁移为 `modules.<pkg>` 显式导入 | **DEFERRED** |
| `modules/gateway_adapters/tools/preview.py` | 39 | `insert` | `tool` | `sys.path.insert(0, str(ROUND / 'host'))` | P2 后续批次按模块清理兄弟导入后迁移为 `modules.<pkg>` 显式导入 | **DEFERRED** |
| `modules/inventory_mapping/src/w257_gt_recorder.py` | 27 | `insert` | `production` | `sys.path.insert(0, str(HERE))` | P2 后续批次按模块清理兄弟导入后迁移为 `modules.<pkg>` 显式导入 | **DEFERRED** |
| `modules/inventory_mapping/src/w257_scene.py` | 40 | `insert` | `production` | `sys.path.insert(0, str(_p))` | P2 后续批次按模块清理兄弟导入后迁移为 `modules.<pkg>` 显式导入 | **DEFERRED** |
| `modules/inventory_mapping/src/w257_vision_node.py` | 56 | `insert` | `production` | `sys.path.insert(0, str(_p))` | P2 后续批次按模块清理兄弟导入后迁移为 `modules.<pkg>` 显式导入 | **DEFERRED** |
| `modules/inventory_mapping/tools/build_scene_w257.py` | 38 | `insert` | `tool` | `sys.path.insert(0, str(B2D / 'tools'))` | P2 后续批次按模块清理兄弟导入后迁移为 `modules.<pkg>` 显式导入 | **DEFERRED** |
| `modules/inventory_mapping/tools/test_anomaly_layer_w257.py` | 17 | `insert` | `test` | `sys.path.insert(0, str(W257 / 'src'))` | 后续批次改为显式包导入（需先收敛被测模块内部兄弟导入） | **DEFERRED** |
| `modules/inventory_mapping/tools/test_inventory_pipeline_w257.py` | 25 | `insert` | `test` | `sys.path.insert(0, str(W257 / 'src'))` | 后续批次改为显式包导入（需先收敛被测模块内部兄弟导入） | **DEFERRED** |
| `modules/inventory_mapping/tools/web_acceptance_w257.py` | 26 | `insert` | `tool` | `sys.path.insert(0, str(ROOT / 'modules/w2_48_web_patrol_closure/tools'))` | P2 后续批次按模块清理兄弟导入后迁移为 `modules.<pkg>` 显式导入 | **DEFERRED** |
| `modules/inventory_mapping/tools/web_drive_mission_w257.py` | 24 | `insert` | `tool` | `sys.path.insert(0, str(ROOT / 'modules/w2_48_web_patrol_closure/tools'))` | P2 后续批次按模块清理兄弟导入后迁移为 `modules.<pkg>` 显式导入 | **DEFERRED** |
| `modules/inventory_mapping/tools/web_evidence_shots_w257.py` | 15 | `insert` | `tool` | `sys.path.insert(0, str(ROOT / 'modules/w2_48_web_patrol_closure/tools'))` | P2 后续批次按模块清理兄弟导入后迁移为 `modules.<pkg>` 显式导入 | **DEFERRED** |
| `modules/map_and_control_ui/src/w266_map_gateway.py` | 53 | `insert` | `stage_or_probe` | `sys.path.insert(0, str(ROOT / 'src'))` | 阶段探针/历史验收脚本暂留，待退役或统一入口 | **RETAINED** |
| `modules/map_and_control_ui/tools/w266_a3_2_evidence.py` | 26 | `insert` | `tool` | `sys.path.insert(0, str(ROOT / 'src'))` | P2 后续批次按模块清理兄弟导入后迁移为 `modules.<pkg>` 显式导入 | **DEFERRED** |
| `modules/map_and_control_ui/tools/w266_a3_evidence.py` | 29 | `insert` | `tool` | `sys.path.insert(0, str(ROOT / 'src'))` | P2 后续批次按模块清理兄弟导入后迁移为 `modules.<pkg>` 显式导入 | **DEFERRED** |
| `modules/map_and_control_ui/tools/w266_a3_evidence.py` | 30 | `insert` | `tool` | `sys.path.insert(0, str(ROOT / 'tools'))` | P2 后续批次按模块清理兄弟导入后迁移为 `modules.<pkg>` 显式导入 | **DEFERRED** |
| `modules/map_and_control_ui/tools/w266_a4_evidence.py` | 32 | `insert` | `tool` | `sys.path.insert(0, str(ROOT / 'src'))` | P2 后续批次按模块清理兄弟导入后迁移为 `modules.<pkg>` 显式导入 | **DEFERRED** |
| `modules/map_and_control_ui/tools/w266_a4_preflight.py` | 26 | `insert` | `tool` | `sys.path.insert(0, str(ROOT / 'src'))` | P2 后续批次按模块清理兄弟导入后迁移为 `modules.<pkg>` 显式导入 | **DEFERRED** |
| `modules/map_and_control_ui/tools/w266_a4_probe.py` | 34 | `insert` | `tool` | `sys.path.insert(0, str(ROOT / 'src'))` | P2 后续批次按模块清理兄弟导入后迁移为 `modules.<pkg>` 显式导入 | **DEFERRED** |
| `modules/map_and_control_ui/tools/w266_stop_stack.py` | 27 | `insert` | `tool` | `sys.path.insert(0, str(ROOT / 'src'))` | P2 后续批次按模块清理兄弟导入后迁移为 `modules.<pkg>` 显式导入 | **DEFERRED** |
| `modules/mission_manager/src/w260_patrol_node.py` | 56 | `insert` | `production` | `sys.path.insert(0, str(Path(__file__).resolve().parent))` | P2 后续批次按模块清理兄弟导入后迁移为 `modules.<pkg>` 显式导入 | **DEFERRED** |
| `modules/mission_manager/tools/sim_driver.py` | 26 | `insert` | `tool` | `sys.path.insert(0, str(HERE.parent / 'src'))` | P2 后续批次按模块清理兄弟导入后迁移为 `modules.<pkg>` 显式导入 | **DEFERRED** |
| `modules/mission_manager/tools/test_w260_offline.py` | 27 | `insert` | `test` | `sys.path.insert(0, str(W260 / 'src'))` | 后续批次改为显式包导入（需先收敛被测模块内部兄弟导入） | **DEFERRED** |
| `modules/mission_manager/tools/test_w260_offline.py` | 28 | `insert` | `test` | `sys.path.insert(0, str(HERE))` | 后续批次改为显式包导入（需先收敛被测模块内部兄弟导入） | **DEFERRED** |
| `modules/mission_manager/tools/test_w260_offline.py` | 702 | `insert` | `test` | `sys.path.insert(0, str(W260 / 'web'))` | 后续批次改为显式包导入（需先收敛被测模块内部兄弟导入） | **DEFERRED** |
| `modules/mission_manager/web/server_w260.py` | 60 | `insert` | `production` | `sys.path.insert(0, str(W260 / 'tools'))` | P2 后续批次按模块清理兄弟导入后迁移为 `modules.<pkg>` 显式导入 | **DEFERRED** |
| `modules/mission_ui/runtime11.py` | 7 | `insert` | `stage_or_probe` | `sys.path.insert(0, str(W10))` | 阶段探针/历史验收脚本暂留，待退役或统一入口 | **RETAINED** |
| `modules/mission_ui_support/runtime10.py` | 13 | `insert` | `stage_or_probe` | `sys.path.insert(0, str(W09))` | 阶段探针/历史验收脚本暂留，待退役或统一入口 | **RETAINED** |
| `modules/navigation_behavior/dynamic_explore.py` | 18 | `insert` | `production` | `sys.path.insert(0, str(HERE.parent / 'control_validation'))` | P2 后续批次按模块清理兄弟导入后迁移为 `modules.<pkg>` 显式导入 | **DEFERRED** |
| `modules/navigation_behavior/keyboard_motion.py` | 11 | `insert` | `production` | `sys.path.insert(0, str(PHASE1))` | P2 后续批次按模块清理兄弟导入后迁移为 `modules.<pkg>` 显式导入 | **DEFERRED** |
| `modules/navigation_behavior/keyboard_motion.py` | 16 | `insert` | `production` | `sys.path.insert(0, str(ART / 'workbench_runtime'))` | P2 后续批次按模块清理兄弟导入后迁移为 `modules.<pkg>` 显式导入 | **DEFERRED** |
| `modules/navigation_behavior/keyboard_motion.py` | 122 | `insert` | `production` | `sys.path.insert(0, str(ART / 'mission_ui'))` | P2 后续批次按模块清理兄弟导入后迁移为 `modules.<pkg>` 显式导入 | **DEFERRED** |
| `modules/navigation_behavior/keyboard_run.py` | 12 | `insert` | `production` | `sys.path.insert(0, str(HERE.parent / 'simulation_standby'))` | P2 后续批次按模块清理兄弟导入后迁移为 `modules.<pkg>` 显式导入 | **DEFERRED** |
| `modules/navigation_behavior/record_keyboard.py` | 5 | `insert` | `production` | `sys.path.insert(0, str(Path(__file__).resolve().parent.parent / 'simulation_standby'))` | P2 后续批次按模块清理兄弟导入后迁移为 `modules.<pkg>` 显式导入 | **DEFERRED** |
| `modules/navigation_behavior/route_arbiter.py` | 11 | `insert` | `production` | `sys.path.insert(0, str(ART / 'mission_ui'))` | P2 后续批次按模块清理兄弟导入后迁移为 `modules.<pkg>` 显式导入 | **DEFERRED** |
| `modules/navigation_behavior/w266_online_launcher.py` | 12 | `insert` | `production` | `sys.path.insert(0, str(R3))` | P2 后续批次按模块清理兄弟导入后迁移为 `modules.<pkg>` 显式导入 | **DEFERRED** |
| `modules/navigation_operator/host/c2_probe.py` | 21 | `insert` | `production` | `sys.path.insert(0, str(ARTIFACTS / 'simulation_standby'))` | P2 后续批次按模块清理兄弟导入后迁移为 `modules.<pkg>` 显式导入 | **DEFERRED** |
| `modules/navigation_operator/host/c2_probe.py` | 22 | `insert` | `production` | `sys.path.insert(0, str(ARTIFACTS / 'map_and_control_ui/src'))` | P2 后续批次按模块清理兄弟导入后迁移为 `modules.<pkg>` 显式导入 | **DEFERRED** |
| `modules/navigation_operator/host/stage_a_run.py` | 24 | `insert` | `production` | `sys.path.insert(0, str(PHASE_A))` | P2 后续批次按模块清理兄弟导入后迁移为 `modules.<pkg>` 显式导入 | **DEFERRED** |
| `modules/navigation_preview/map_arbiter.py` | 14 | `insert` | `stage_or_probe` | `sys.path.insert(0, str(ARTIFACTS / 'workbench_runtime'))` | 阶段探针/历史验收脚本暂留，待退役或统一入口 | **RETAINED** |
| `modules/navigation_preview/map_arbiter.py` | 86 | `insert` | `stage_or_probe` | `sys.path.insert(0, str(ARTIFACTS / 'mission_ui'))` | 阶段探针/历史验收脚本暂留，待退役或统一入口 | **RETAINED** |
| `modules/navigation_preview/nav_session.py` | 22 | `insert` | `stage_or_probe` | `sys.path.insert(0, str(P2))` | 阶段探针/历史验收脚本暂留，待退役或统一入口 | **RETAINED** |
| `modules/navigation_preview/shared.py` | 13 | `insert` | `stage_or_probe` | `sys.path.insert(0, str(P1))` | 阶段探针/历史验收脚本暂留，待退役或统一入口 | **RETAINED** |
| `modules/obstacles_and_voice/host/live_routes.py` | 16 | `insert` | `production` | `sys.path.insert(0, str(ROUND / 'workers/obstacle'))` | P2 后续批次按模块清理兄弟导入后迁移为 `modules.<pkg>` 显式导入 | **DEFERRED** |
| `modules/obstacles_and_voice/host/live_server.py` | 11 | `insert` | `production` | `sys.path.insert(0, str(HERE.parents[1] / 'patrol_integration/integration/host'))` | P2 后续批次按模块清理兄弟导入后迁移为 `modules.<pkg>` 显式导入 | **DEFERRED** |
| `modules/obstacles_and_voice/host/observations.py` | 9 | `insert` | `production` | `sys.path.insert(0, str(ROUND.parent / 'gateway_adapters/host'))` | P2 后续批次按模块清理兄弟导入后迁移为 `modules.<pkg>` 显式导入 | **DEFERRED** |
| `modules/obstacles_and_voice/tools/preview.py` | 11 | `insert` | `tool` | `sys.path.insert(0, str(ROUND / 'host'))` | P2 后续批次按模块清理兄弟导入后迁移为 `modules.<pkg>` 显式导入 | **DEFERRED** |
| `modules/obstacles_and_voice/workers/obstacle/test_placement.py` | 18 | `insert` | `test` | `sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))` | 后续批次改为显式包导入（需先收敛被测模块内部兄弟导入） | **DEFERRED** |
| `modules/patrol_integration/integration/host/b_motion_observer.py` | 9 | `insert` | `production` | `sys.path.insert(0, str(Path(__file__).resolve().parents[3] / 'simulation_standby'))` | P2 后续批次按模块清理兄弟导入后迁移为 `modules.<pkg>` 显式导入 | **DEFERRED** |
| `modules/patrol_integration/integration/host/b_stop_worker.py` | 8 | `insert` | `production` | `sys.path.insert(0, str(Path(__file__).resolve().parents[3] / 'stop_evidence_tools'))` | P2 后续批次按模块清理兄弟导入后迁移为 `modules.<pkg>` 显式导入 | **DEFERRED** |
| `modules/patrol_integration/integration/host/c5_arbiter.py` | 29 | `insert` | `production` | `sys.path.insert(0, str(PHASE_A))` | P2 后续批次按模块清理兄弟导入后迁移为 `modules.<pkg>` 显式导入 | **DEFERRED** |
| `modules/patrol_integration/integration/host/c5_arbiter.py` | 35 | `insert` | `production` | `sys.path.insert(0, str(ARTIFACTS / 'workbench_runtime'))` | P2 后续批次按模块清理兄弟导入后迁移为 `modules.<pkg>` 显式导入 | **DEFERRED** |
| `modules/patrol_integration/integration/host/c5_arbiter.py` | 281 | `insert` | `production` | `sys.path.insert(0, str(ARTIFACTS / 'mission_ui'))` | P2 后续批次按模块清理兄弟导入后迁移为 `modules.<pkg>` 显式导入 | **DEFERRED** |
| `modules/patrol_integration/integration/host/c5_stage.py` | 29 | `insert` | `production` | `sys.path.insert(0, str(PHASE_A))` | P2 后续批次按模块清理兄弟导入后迁移为 `modules.<pkg>` 显式导入 | **DEFERRED** |
| `modules/patrol_integration/integration/host/c6_codex_bridge.py` | 75 | `insert` | `production` | `sys.path.insert(0, str(codex))` | P2 后续批次按模块清理兄弟导入后迁移为 `modules.<pkg>` 显式导入 | **DEFERRED** |
| `modules/patrol_integration/integration/host/c6_stage.py` | 32 | `insert` | `production` | `sys.path.insert(0, str(PHASE_A))` | P2 后续批次按模块清理兄弟导入后迁移为 `modules.<pkg>` 显式导入 | **DEFERRED** |
| `modules/patrol_integration/integration/host/patrol_backend.py` | 26 | `insert` | `production` | `sys.path.insert(0, str(HERE))` | P2 后续批次按模块清理兄弟导入后迁移为 `modules.<pkg>` 显式导入 | **DEFERRED** |
| `modules/patrol_integration/integration/host/patrol_backend.py` | 36 | `insert` | `production` | `sys.path.insert(0, str(C2_HOST))` | P2 后续批次按模块清理兄弟导入后迁移为 `modules.<pkg>` 显式导入 | **DEFERRED** |
| `modules/patrol_integration/integration/host/patrol_backend.py` | 37 | `insert` | `production` | `sys.path.insert(0, str(HERE))` | P2 后续批次按模块清理兄弟导入后迁移为 `modules.<pkg>` 显式导入 | **DEFERRED** |
| `modules/patrol_integration/integration/host/patrol_worker.py` | 47 | `slice_or_aug` | `production` | `sys.path[:0] = [str(W260 / 'src'), str(W257 / 'src'), str(C2), str(C3), str(HERE)]` | P2 后续批次按模块清理兄弟导入后迁移为 `modules.<pkg>` 显式导入 | **DEFERRED** |
| `modules/patrol_integration/integration/host/patrol_worker.py` | 49 | `insert` | `production` | `sys.path.insert(0, str(ART / 'warehouse_scenarios'))` | P2 后续批次按模块清理兄弟导入后迁移为 `modules.<pkg>` 显式导入 | **DEFERRED** |
| `modules/patrol_integration/integration/host/server.py` | 19 | `insert` | `production` | `sys.path.insert(0, str(HERE))` | P2 后续批次按模块清理兄弟导入后迁移为 `modules.<pkg>` 显式导入 | **DEFERRED** |
| `modules/patrol_integration/integration/host/server.py` | 20 | `insert` | `production` | `sys.path.insert(0, str(HERE.parent / 'vendor' / 'gamepad'))` | P2 后续批次按模块清理兄弟导入后迁移为 `modules.<pkg>` 显式导入 | **DEFERRED** |
| `modules/patrol_integration/integration/host/server.py` | 21 | `insert` | `production` | `sys.path.insert(0, str(HERE.parent / 'vendor' / 'ai_task'))` | P2 后续批次按模块清理兄弟导入后迁移为 `modules.<pkg>` 显式导入 | **DEFERRED** |
| `modules/patrol_integration/integration/host/task_operator.py` | 17 | `insert` | `production` | `sys.path.insert(0, str(PHASE_A))` | P2 后续批次按模块清理兄弟导入后迁移为 `modules.<pkg>` 显式导入 | **DEFERRED** |
| `modules/patrol_integration/integration/host/w267_16_arbiter.py` | 33 | `insert` | `production` | `sys.path.insert(0, str(PHASE_A))` | P2 后续批次按模块清理兄弟导入后迁移为 `modules.<pkg>` 显式导入 | **DEFERRED** |
| `modules/patrol_integration/integration/host/w267_16_arbiter.py` | 39 | `insert` | `production` | `sys.path.insert(0, str(ARTIFACTS / 'workbench_runtime'))` | P2 后续批次按模块清理兄弟导入后迁移为 `modules.<pkg>` 显式导入 | **DEFERRED** |
| `modules/patrol_integration/integration/host/w267_16_arbiter.py` | 293 | `insert` | `production` | `sys.path.insert(0, str(ARTIFACTS / 'mission_ui'))` | P2 后续批次按模块清理兄弟导入后迁移为 `modules.<pkg>` 显式导入 | **DEFERRED** |
| `modules/patrol_integration/integration/host/w267_16_stage.py` | 34 | `insert` | `production` | `sys.path.insert(0, str(PHASE_A))` | P2 后续批次按模块清理兄弟导入后迁移为 `modules.<pkg>` 显式导入 | **DEFERRED** |
| `modules/patrol_integration/integration/host/w267_17_b_stage.py` | 35 | `insert` | `production` | `sys.path.insert(0, str(PHASE_A))` | P2 后续批次按模块清理兄弟导入后迁移为 `modules.<pkg>` 显式导入 | **DEFERRED** |
| `modules/patrol_integration/integration/vendor/ai_task/task_planner.py` | 161 | `insert` | `production` | `sys.path.insert(0, candidate)` | P2 后续批次按模块清理兄弟导入后迁移为 `modules.<pkg>` 显式导入 | **DEFERRED** |
| `modules/patrol_integration/tools/live_ai_same_station.py` | 14 | `insert` | `tool` | `sys.path.insert(0, str(HERE.parent.parent / 'ros_telemetry' / 'integration' / 'tools'))` | P2 后续批次按模块清理兄弟导入后迁移为 `modules.<pkg>` 显式导入 | **DEFERRED** |
| `modules/patrol_integration/tools/live_drive_ai_check.py` | 19 | `insert` | `tool` | `sys.path.insert(0, str(B.parent / 'ros_telemetry' / 'integration' / 'tools'))` | P2 后续批次按模块清理兄弟导入后迁移为 `modules.<pkg>` 显式导入 | **DEFERRED** |
| `modules/patrol_integration/tools/live_interaction_check.py` | 18 | `insert` | `tool` | `sys.path.insert(0, str(B.parent / 'ros_telemetry' / 'integration' / 'tools'))` | P2 后续批次按模块清理兄弟导入后迁移为 `modules.<pkg>` 显式导入 | **DEFERRED** |
| `modules/patrol_integration/tools/preview_workbench.py` | 23 | `slice_or_aug` | `tool` | `sys.path[:0] = [str(ROUND / 'tools'), str(ROUND / 'integration/host'), str(ROUND / 'integration/vendor/ai_task')]` | P2 后续批次按模块清理兄弟导入后迁移为 `modules.<pkg>` 显式导入 | **DEFERRED** |
| `modules/reporting/host/gateway_candidate.py` | 12 | `insert` | `production` | `sys.path.insert(0, str(ROUND / 'host'))` | P2 后续批次按模块清理兄弟导入后迁移为 `modules.<pkg>` 显式导入 | **DEFERRED** |
| `modules/reporting/host/gateway_candidate.py` | 17 | `insert` | `production` | `sys.path.insert(0, str(PREVIOUS / 'host'))` | P2 后续批次按模块清理兄弟导入后迁移为 `modules.<pkg>` 显式导入 | **DEFERRED** |
| `modules/reporting/host/region_patrol.py` | 22 | `insert` | `production` | `sys.path.insert(0, str(vendor))` | P2 后续批次按模块清理兄弟导入后迁移为 `modules.<pkg>` 显式导入 | **DEFERRED** |
| `modules/reporting/host/report_handoff.py` | 90 | `insert` | `production` | `sys.path.insert(0, str(host))` | P2 后续批次按模块清理兄弟导入后迁移为 `modules.<pkg>` 显式导入 | **DEFERRED** |
| `modules/reporting/host/ros_probe.py` | 39 | `insert` | `production` | `sys.path.insert(0, str(ARTIFACTS / 'map_and_control_ui/src'))` | P2 后续批次按模块清理兄弟导入后迁移为 `modules.<pkg>` 显式导入 | **DEFERRED** |
| `modules/reporting/host/w267_17_b_stage.py` | 30 | `insert` | `production` | `sys.path.insert(0, str(BASE.parent))` | P2 后续批次按模块清理兄弟导入后迁移为 `modules.<pkg>` 显式导入 | **DEFERRED** |
| `modules/ros_telemetry/integration/host/c5_arbiter.py` | 29 | `insert` | `stage_or_probe` | `sys.path.insert(0, str(PHASE_A))` | 阶段探针/历史验收脚本暂留，待退役或统一入口 | **RETAINED** |
| `modules/ros_telemetry/integration/host/c5_arbiter.py` | 35 | `insert` | `stage_or_probe` | `sys.path.insert(0, str(ARTIFACTS / 'workbench_runtime'))` | 阶段探针/历史验收脚本暂留，待退役或统一入口 | **RETAINED** |
| `modules/ros_telemetry/integration/host/c5_arbiter.py` | 281 | `insert` | `stage_or_probe` | `sys.path.insert(0, str(ARTIFACTS / 'mission_ui'))` | 阶段探针/历史验收脚本暂留，待退役或统一入口 | **RETAINED** |
| `modules/ros_telemetry/integration/host/c5_stage.py` | 29 | `insert` | `stage_or_probe` | `sys.path.insert(0, str(PHASE_A))` | 阶段探针/历史验收脚本暂留，待退役或统一入口 | **RETAINED** |
| `modules/ros_telemetry/integration/host/c6_codex_bridge.py` | 44 | `insert` | `stage_or_probe` | `sys.path.insert(0, str(CODEX))` | 阶段探针/历史验收脚本暂留，待退役或统一入口 | **RETAINED** |
| `modules/ros_telemetry/integration/host/c6_stage.py` | 32 | `insert` | `stage_or_probe` | `sys.path.insert(0, str(PHASE_A))` | 阶段探针/历史验收脚本暂留，待退役或统一入口 | **RETAINED** |
| `modules/ros_telemetry/integration/host/patrol_worker.py` | 39 | `slice_or_aug` | `stage_or_probe` | `sys.path[:0] = [str(W260 / 'src'), str(W257 / 'src'), str(C2), str(C3), str(HERE)]` | 阶段探针/历史验收脚本暂留，待退役或统一入口 | **RETAINED** |
| `modules/ros_telemetry/integration/host/server.py` | 20 | `insert` | `stage_or_probe` | `sys.path.insert(0, str(HERE))` | 阶段探针/历史验收脚本暂留，待退役或统一入口 | **RETAINED** |
| `modules/ros_telemetry/integration/host/server.py` | 21 | `insert` | `stage_or_probe` | `sys.path.insert(0, str(HERE.parent / 'vendor' / 'gamepad'))` | 阶段探针/历史验收脚本暂留，待退役或统一入口 | **RETAINED** |
| `modules/ros_telemetry/integration/host/server.py` | 22 | `insert` | `stage_or_probe` | `sys.path.insert(0, str(HERE.parent / 'vendor' / 'ai_task'))` | 阶段探针/历史验收脚本暂留，待退役或统一入口 | **RETAINED** |
| `modules/ros_telemetry/integration/host/telemetry_backend.py` | 26 | `insert` | `stage_or_probe` | `sys.path.insert(0, str(HERE))` | 阶段探针/历史验收脚本暂留，待退役或统一入口 | **RETAINED** |
| `modules/ros_telemetry/integration/host/telemetry_backend.py` | 33 | `insert` | `stage_or_probe` | `sys.path.insert(0, str(C2_HOST))` | 阶段探针/历史验收脚本暂留，待退役或统一入口 | **RETAINED** |
| `modules/ros_telemetry/integration/host/telemetry_backend.py` | 34 | `insert` | `stage_or_probe` | `sys.path.insert(0, str(HERE))` | 阶段探针/历史验收脚本暂留，待退役或统一入口 | **RETAINED** |
| `modules/ros_telemetry/integration/host/w267_16_arbiter.py` | 33 | `insert` | `stage_or_probe` | `sys.path.insert(0, str(PHASE_A))` | 阶段探针/历史验收脚本暂留，待退役或统一入口 | **RETAINED** |
| `modules/ros_telemetry/integration/host/w267_16_arbiter.py` | 39 | `insert` | `stage_or_probe` | `sys.path.insert(0, str(ARTIFACTS / 'workbench_runtime'))` | 阶段探针/历史验收脚本暂留，待退役或统一入口 | **RETAINED** |
| `modules/ros_telemetry/integration/host/w267_16_arbiter.py` | 293 | `insert` | `stage_or_probe` | `sys.path.insert(0, str(ARTIFACTS / 'mission_ui'))` | 阶段探针/历史验收脚本暂留，待退役或统一入口 | **RETAINED** |
| `modules/ros_telemetry/integration/host/w267_16_stage.py` | 34 | `insert` | `stage_or_probe` | `sys.path.insert(0, str(PHASE_A))` | 阶段探针/历史验收脚本暂留，待退役或统一入口 | **RETAINED** |
| `modules/session_launch/tools/preview.py` | 14 | `insert` | `tool` | `sys.path.insert(0, str(ROOT / 'host'))` | P2 后续批次按模块清理兄弟导入后迁移为 `modules.<pkg>` 显式导入 | **DEFERRED** |
| `modules/simulation_standby/arbiter_standby.py` | 11 | `insert` | `stage_or_probe` | `sys.path.insert(0, str(ART / 'workbench_runtime'))` | 阶段探针/历史验收脚本暂留，待退役或统一入口 | **RETAINED** |
| `modules/simulation_standby/arbiter_standby.py` | 54 | `insert` | `stage_or_probe` | `sys.path.insert(0, str(ART / 'mission_ui'))` | 阶段探针/历史验收脚本暂留，待退役或统一入口 | **RETAINED** |
| `modules/simulation_standby/common.py` | 24 | `insert` | `stage_or_probe` | `sys.path.insert(0, str(CLOSEOUT))` | 阶段探针/历史验收脚本暂留，待退役或统一入口 | **RETAINED** |
| `modules/simulation_standby/common.py` | 27 | `insert` | `stage_or_probe` | `sys.path.insert(0, str(expected.parent))` | 阶段探针/历史验收脚本暂留，待退役或统一入口 | **RETAINED** |
| `modules/standby_probes/src/live_server.py` | 234 | `insert` | `stage_or_probe` | `sys.path.insert(0, str(PHASE1))` | 阶段探针/历史验收脚本暂留，待退役或统一入口 | **RETAINED** |
| `modules/station_observation/capture_live.py` | 14 | `insert` | `production` | `sys.path.insert(0, str(HERE.parent / 'navigation_operator/tools'))` | P2 后续批次按模块清理兄弟导入后迁移为 `modules.<pkg>` 显式导入 | **DEFERRED** |
| `modules/station_observation/contract.py` | 11 | `insert` | `production` | `sys.path.insert(0, str(C2 / 'host'))` | P2 后续批次按模块清理兄弟导入后迁移为 `modules.<pkg>` 显式导入 | **DEFERRED** |
| `modules/station_observation/mission.py` | 21 | `slice_or_aug` | `production` | `sys.path[:0] = [str(W260 / 'src'), str(W257 / 'src')]` | P2 后续批次按模块清理兄弟导入后迁移为 `modules.<pkg>` 显式导入 | **DEFERRED** |
| `modules/station_observation/stage_a_run.py` | 13 | `insert` | `production` | `sys.path.insert(0, str(C2_HOST))` | P2 后续批次按模块清理兄弟导入后迁移为 `modules.<pkg>` 显式导入 | **DEFERRED** |
| `modules/stop_evidence_tools/formal_patrol.py` | 61 | `insert` | `stage_or_probe` | `sys.path.insert(0, str(source.parent))` | 阶段探针/历史验收脚本暂留，待退役或统一入口 | **RETAINED** |
| `modules/stop_evidence_tools/mission.py` | 20 | `insert` | `stage_or_probe` | `sys.path.insert(0, str(R3 / 'candidate_console'))` | 阶段探针/历史验收脚本暂留，待退役或统一入口 | **RETAINED** |
| `modules/stop_evidence_tools/runtime.py` | 11 | `slice_or_aug` | `stage_or_probe` | `sys.path[:0] = [str(R2 / 'src'), str(R2 / 'tools'), str(HANDOFFS / 'stop_protocol'), str(HANDOFFS / 'stop_probe'), str(R` | 阶段探针/历史验收脚本暂留，待退役或统一入口 | **RETAINED** |
| `modules/stop_integration/candidate_8848/backend/src/w266_map_gateway.py` | 59 | `insert` | `stage_or_probe` | `sys.path.insert(0, str(ROOT / 'src'))` | 阶段探针/历史验收脚本暂留，待退役或统一入口 | **RETAINED** |
| `modules/stop_integration/candidate_8848/backend/tools/w266_send_goal.py` | 106 | `insert` | `tool` | `sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'src'))` | P2 后续批次按模块清理兄弟导入后迁移为 `modules.<pkg>` 显式导入 | **DEFERRED** |
| `modules/stop_integration/candidate_8848/backend/tools/w266_stop_stack.py` | 14 | `insert` | `tool` | `sys.path.insert(0, str(ROOT / 'src'))` | P2 后续批次按模块清理兄弟导入后迁移为 `modules.<pkg>` 显式导入 | **DEFERRED** |
| `modules/stop_probe/test_stop_r1.py` | 21 | `insert` | `test` | `sys.path.insert(0, str(BASE / 'backend' / 'src'))` | 后续批次改为显式包导入（需先收敛被测模块内部兄弟导入） | **DEFERRED** |
| `modules/stop_probe/test_stop_r1.py` | 22 | `insert` | `test` | `sys.path.insert(0, str(BASE / 'backend' / 'tools'))` | 后续批次改为显式包导入（需先收敛被测模块内部兄弟导入） | **DEFERRED** |
| `modules/stop_protocol/test_integration.py` | 253 | `insert` | `test` | `sys.path.insert(1, str(Path(sys.argv[2])) + '/w2_67_07')` | 后续批次改为显式包导入（需先收敛被测模块内部兄弟导入） | **DEFERRED** |
| `modules/vision_live_tools/src/b2f_pipeline.py` | 39 | `insert` | `stage_or_probe` | `sys.path.insert(0, str(_p))` | 阶段探针/历史验收脚本暂留，待退役或统一入口 | **RETAINED** |
| `modules/vision_live_tools/src/score_live.py` | 35 | `insert` | `stage_or_probe` | `sys.path.insert(0, str(W50 / 'tools'))` | 阶段探针/历史验收脚本暂留，待退役或统一入口 | **RETAINED** |
| `modules/vision_regions/tools/evaluate_roi.py` | 28 | `insert` | `tool` | `sys.path.insert(0, str(HERE / 'tools'))` | P2 后续批次按模块清理兄弟导入后迁移为 `modules.<pkg>` 显式导入 | **DEFERRED** |
| `modules/vision_regions/tools/fit_camera_height.py` | 24 | `insert` | `tool` | `sys.path.insert(0, str(HERE / 'tools'))` | P2 后续批次按模块清理兄弟导入后迁移为 `modules.<pkg>` 显式导入 | **DEFERRED** |
| `modules/vision_regions/tools/make_world_map.py` | 13 | `insert` | `tool` | `sys.path.insert(0, str(HERE / 'tools'))` | P2 后续批次按模块清理兄弟导入后迁移为 `modules.<pkg>` 显式导入 | **DEFERRED** |
| `modules/vision_regions/tools/plan_route_roi.py` | 18 | `insert` | `tool` | `sys.path.insert(0, str(HERE / 'tools'))` | P2 后续批次按模块清理兄弟导入后迁移为 `modules.<pkg>` 显式导入 | **DEFERRED** |
| `modules/vision_regions/tools/roi_mapper.py` | 60 | `insert` | `tool` | `sys.path.insert(0, str(W50 / 'vision'))` | P2 后续批次按模块清理兄弟导入后迁移为 `modules.<pkg>` 显式导入 | **DEFERRED** |
| `modules/workbench_runtime/runtime12.py` | 7 | `insert` | `production` | `sys.path.insert(0, str(R1))` | P2 后续批次按模块清理兄弟导入后迁移为 `modules.<pkg>` 显式导入 | **DEFERRED** |
| `modules/workbench_runtime/viewpoints.py` | 16 | `insert` | `production` | `sys.path.insert(0, str(runtime10.W257 / 'src'))` | P2 后续批次按模块清理兄弟导入后迁移为 `modules.<pkg>` 显式导入 | **DEFERRED** |
| `test_admission_integration.py` | 12 | `insert` | `test` | `sys.path.insert(0, str(ROOT / 'modules/reporting/host'))` | 后续批次改为显式包导入（需先收敛被测模块内部兄弟导入） | **DEFERRED** |
| `test_collector_handoff.py` | 12 | `insert` | `test` | `sys.path.insert(0, str(Path(__file__).resolve().parent / 'modules/reporting/host'))` | 后续批次改为显式包导入（需先收敛被测模块内部兄弟导入） | **DEFERRED** |
| `test_gateway_binding.py` | 13 | `insert` | `test` | `sys.path.insert(0, str(HOST))` | 后续批次改为显式包导入（需先收敛被测模块内部兄弟导入） | **DEFERRED** |
| `test_gt_tail.py` | 6 | `insert` | `test` | `sys.path.insert(0, str(Path(__file__).parent / 'modules/navigation_preview'))` | 已改为显式 `modules.*` 包导入 | **MIGRATED** |
| `test_module_ownership.py` | 70 | `insert` | `test` | `sys.path.insert(0, sibling_dir)` | 后续批次改为显式包导入（需先收敛被测模块内部兄弟导入） | **DEFERRED** |
| `test_round_brief.py` | 10 | `slice_or_aug` | `test` | `sys.path[:0] = [str(ART / 'patrol_integration/integration/host'), str(ART / 'reporting/host')]` | 后续批次改为显式包导入（需先收敛被测模块内部兄弟导入） | **DEFERRED** |
| `test_round_brief.py` | 15 | `slice_or_aug` | `test` | `sys.path[:0] = [str(ART / 'mission_manager/src'), str(ART / 'mission_manager/tools')]` | 后续批次改为显式包导入（需先收敛被测模块内部兄弟导入） | **DEFERRED** |
| `test_round_brief.py` | 13 | `insert` | `test` | `sys.path.insert(0, str(ART / 'warehouse_scenarios'))` | 已改为显式 `modules.*` 包导入 | **MIGRATED** |

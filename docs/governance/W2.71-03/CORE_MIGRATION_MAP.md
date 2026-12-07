# W2.71-03：核心迁移映射与历史实现处置表

## 一、已完成的核心收敛映射（W2.70 → W2.71-02 累计生效）

| 迁移维度 | 原路径 / 旧实现 | 现行唯一正式实现 | 当前状态 |
| --- | --- | --- | --- |
| 报告与巡检后端 | `modules/reporting/host/backend.py`（旧副本） | `modules/patrol_integration/integration/host/patrol_backend.py` + `admission.py` 显式组合 | **已收敛**（旧副本归档于 D 盘） |
| 遥测静态 JS | `modules/ros_telemetry/integration/web/static/{gamepad,region-selection,telemetry}.js` | `frontend/workbench/static/` 唯一正式静态源 | **已收敛**（HTTP 200 逐字节回归通过） |
| `backend/` 启动导入 | `backend/round_session.py` 2 处 `sys.path` + `serve_session.py`/`test_round_stock.py` 隐藏短名导入 | 显式包导入 `modules.patrol_integration.*`、`modules.warehouse_scenarios.*` | **已收敛**（`backend/` 0 `sys.path`） |
| W2.60 历史查阅与评分 | C 盘 `robotics_patrol_simulation/artifacts/w2_60_patrol_manager/runs` | `modules/mission_manager/tools/history_paths.py` → D 盘只读归档 | **已迁移并释放 C 源** |
| W2.67-19 离线预览 | 硬编码 C 盘 `w2_67_17_b/integration/runs/...` | `modules/obstacles_and_voice/tools/preview.py` → D 盘只读归档 | **已迁移并释放 C 源** |
| 报告归档写入隔离 | `report_handoff.py` 失败时直写归档内 `collector_fallback/` | `modules/reporting/host/report_handoff.py` 阻断只读归档写 + `--expected-dest` | **已加固并释放 W2.68.2 C 源** |
| 17 项零差异重复文件 | `stop_probe/stop_submission.py`、`ros_telemetry/vendor/{ai_task,gamepad}`、`ros_telemetry/host` 2 项、`control_validation` 9 项 | 唯一正式所有者 + 15 行纯转发 shim（17/17 校验通过） | **已收敛**（净减 3,879 行） |
| 预览上下文动态加载 | `modules/patrol_integration/tools/formal_preview_context.py` `spec_from_file_location` | 惰性显式包导入 `modules.patrol_integration.integration.host.context` | **已收敛** |

---

## 二、不再作为正式维护对象的旧实现（标记退役/只读，不强制删除）

- `modules/ros_telemetry/integration/host/telemetry_backend.py` 及阶段 `ros_telemetry/integration/` 副本（仅保留旧静态 HTTP 兼容回归，不再新增功能）。
- `modules/control_validation/` 阶段 12 独立验收快照（9 项已转薄转发 shim，其余冻结只读）。
- 7 份阶段 `app.js` 演进快照（正式前端仅维护 `frontend/{session,workbench}/static/app.js` 与 `modules/mission_manager/web/static/app.js`）。
- 冻结旧树与 D 盘三批归档（W2.60、W2.67-17-B、W2.68.2 single）：永久保存于 D 盘，不再维护。

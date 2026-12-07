# W2.71-03：仓储机器人正式核心架构（CORE ARCHITECTURE）

**架构方针**：以「可长期运行、可由人类开发者 5 分钟定位与维护的产品工程」为核心，基于 W2.71-02 已确立的仓库根命名空间包（`backend.*`、`modules.<domain>.*`、`tools.*`），锁定 **13 个核心业务模块** 的唯一正式实现与调用链，不再为了形式整齐搬迁文件或收集历史代码。

---

## 一、唯一正式启动与运行链

```mermaid
flowchart TD
    Entry["总启动入口: start_demo.cmd / serve_session.py"] --> Outer["外层工作台与轮次监管: backend/serve_session.py + backend/round_session.py"]
    Outer --> Launcher["集成启动器: modules/session_launch/run_integrated.sh"]
    Outer --> Gate["内层准入网关: modules/reporting/host/gateway_candidate.py"]
    Launcher --> Gate
    Launcher --> Sim["Gazebo Harmonic + ROS 2 Jazzy + Nav2 / Costmap / Collision Monitor"]
    Gate --> Recheck["中文智能补检层: modules/session_launch/host/autonomy_gateway.py"]
    Recheck --> CamVoice["相机与中文语音层: modules/camera_and_voice/host/gateway.py"]
    CamVoice --> Obs["动态障碍层: modules/obstacles_and_voice/host/live_server.py"]
    Obs --> PatrolBench["巡检工作台与仲裁: modules/patrol_integration/integration/host/{server,patrol_backend,w267_16_arbiter}.py"]
    PatrolBench --> Worker["巡检执行与引擎: patrol_worker.py + patrol_engine.py -> modules/mission_manager/src/w260_manager.py"]
    Worker --> Sim
    Sim --> Vision["视觉与货位库存: w257_vision_node.py + station_observation/inventory.py + backend/round_ledger.py"]
    Vision --> Worker
    Sim --> Telemetry["只读遥测: modules/ros_telemetry/workstreams/ros_telemetry/telemetry_collector.py"]
    Telemetry --> Outer
    Worker --> Collector["证据与报告交接: modules/reporting/host/{report_handoff,evidence}.py"]
    Collector --> Outer
```

---

## 二、新人 5 分钟定位地图

| 我想找什么？ | 唯一正式路径 |
| --- | --- |
| 一键启动 / 停止仿真工作台 | `serve_session.py` / `start_demo.cmd` / `stop_session.sh` |
| 轮次生命周期与会话管理 | `backend/round_session.py`、`backend/serve_session.py` |
| Web 前端（外层会话 + 内层工作台） | `frontend/session/static/app.js`、`frontend/workbench/static/app.js` |
| System Readiness 准入与门禁 | `modules/reporting/host/admission.py`、`gateway_candidate.py` |
| Motion Arbiter 与紧急 STOP | `modules/patrol_integration/integration/host/w267_16_arbiter.py`、`modules/session_launch/request_stop.sh` |
| W2.60 MissionEngine 任务状态机 | `modules/mission_manager/src/w260_manager.py` |
| 自动巡检与主动观测驱动 | `modules/patrol_integration/integration/host/{patrol_worker,patrol_engine}.py` |
| Nav2 / 地图 / 场景与箱体配置 | `indoor_patrol/warehouse/`、`packages/nav2/`、`modules/warehouse_scenarios/`、`modules/navigation_operator/` |
| 视觉识别与库存台账 | `modules/inventory_mapping/src/w257_vision_node.py`、`modules/station_observation/inventory.py`、`backend/round_ledger.py` |
| 中文智能补检与语音 | `modules/session_launch/host/autonomy_gateway.py`、`modules/camera_and_voice/host/gateway.py` |
| 动态障碍投放与离线预览 | `modules/obstacles_and_voice/host/live_server.py`、`modules/obstacles_and_voice/tools/preview.py` |
| Evidence Collector 与报告生成 | `modules/reporting/host/{report_handoff,evidence}.py` |
| 离线回归与导入门禁 | `python3 -B -m unittest discover`、`python3 -B tools/check_import_architecture.py` |

---

## 三、核心架构边界

1. **零历史候选目录依赖**：正式启动链全部运行在 `robotics_patrol_simulation_github` 内，不依赖 C 盘任何旧 W2.xxx 目录，也不直接依赖 D 盘未集成候选（W2.69.1 / W2.69.2）。
2. **数据与源码严格分离**：运行产物落入 `modules/session_launch/{logs,runs,reports,evidence}/`（Git 忽略）；历史运行证据统一归档于 D 盘只读目录，并通过 `history_paths.py` / `W26717B_ARCHIVE_RUN` / `report_handoff.py` 只读访问。
3. **冻结安全与运动能力**：W2.60 状态机、W2.67 Arbiter/STOP、Readiness Gate、Nav2/Costmap/Collision Monitor、动态障碍、补检、主动观测与 Evidence Collector 保持冻结，任何行为变更须专项授权与真实仿真验收。

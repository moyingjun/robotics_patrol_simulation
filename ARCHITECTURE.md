# 项目地图

正式工作区位于现有 `robotics_patrol_simulation_github` 检出，业务基线为 GitHub `main`。从根目录 [启动和停止](INSTALL.md)，从 [开发流程](DEVELOPMENT_WORKFLOW.md) 运行测试与准备提交，从 [治理记录](docs/governance/W2.70.md) 查历史证据与归档路径。

| 业务 | 正式入口与职责 |
| --- | --- |
| Bringup | [serve_session.py](serve_session.py) → [轮次管理](backend/round_session.py) → [集成启动器](modules/session_launch/run_integrated.sh)，负责启动、换轮、回收与运行目录 |
| Robot Description | [机器人描述](indoor_patrol/warehouse/robot)、[仿真启动车间](modules/simulation_standby) 配合生成机器人模型 |
| Simulation | [warehouse_scenarios](modules/warehouse_scenarios) 提供派生场景，启动器负责隔离运行 |
| Navigation | [navigation_operator](modules/navigation_operator)、[inventory_mapping](modules/inventory_mapping)、[navigation_behavior](modules/navigation_behavior) 接入导航、定位、地图和行为树 |
| Mission Engine | [巡检工作线程](modules/patrol_integration/integration/host/patrol_worker.py) 对接任务与 ROS [Mission Manager](modules/mission_manager/src/w260_manager.py) |
| Patrol | [巡检引擎](modules/patrol_integration/integration/host/patrol_engine.py) 与 [任务工作流](modules/patrol_integration/integration/host/task_workflow.py) 处理任务生命周期 |
| Perception | [视觉节点](modules/inventory_mapping/src/w257_vision_node.py) 及 [身份和箱体颜色](modules/warehouse_scenarios/warehouse_identity.py) |
| Inventory | [货位状态](modules/inventory_mapping/src/w257_inventory.py)、[货品目录](modules/warehouse_catalog) 与 [轮次台账](backend/round_ledger.py) |
| Active Observation | [站点观测](modules/station_observation) 及 [场景观测工具](modules/warehouse_scenarios) 负责观测和补拍证据 |
| Recovery | [巡检引擎](modules/patrol_integration/integration/host/patrol_engine.py) 处理失败后的任务级恢复，沿用 Nav2 行为 |
| Safety | [准入与就绪](modules/reporting/host/admission.py)、[运动仲裁入口](modules/patrol_integration/integration/host/w267_16_arbiter.py) 和 [停止请求](modules/session_launch/request_stop.sh) |
| Reporting | [证据和报告交接](modules/reporting/host/report_handoff.py)、[任务摘要](modules/patrol_integration/integration/host/acceptance_brief.py)、[归档兜底](backend/archive_task_fallback.py) |
| Workbench | [frontend/workbench](frontend/workbench) 和 [frontend/session](frontend/session) 通过 [外层 HTTP 工作台](backend/serve_session.py) 与内层网关通信 |
| Shared Interfaces | [任务契约](modules/patrol_integration/integration/host/task_contract.py)、ROS 动作与状态话题、运行目录中的任务和停止回执 |

```mermaid
flowchart TD
    Browser --> Session["外层 HTTP 工作台与轮次管理"]
    Session --> Launch["run_integrated.sh"]
    Session --> Gate["内层 HTTP 网关与准入"]
    Launch --> Gate
    Launch --> Sim["Gazebo 与 ROS 2"]
    Gate --> Layers["补检、相机语音和障碍路由"]
    Layers --> Bench["巡检工作台控制适配"]
    Bench --> Worker["巡检引擎与任务线程"]
    Bench --> Arbiter["运动仲裁与 STOP"]
    Worker --> Nav["Nav2 动作与恢复"]
    Nav --> Sim
    Sim --> Vision["相机识别与货位状态"]
    Vision --> Worker
    Worker --> Evidence["证据、简报和归档"]
    Evidence --> Session
```

外层负责轮次和历史访问。内层入口由启动器绑定到 `modules/reporting/host/gateway_candidate.py`，依次复用 `session_launch`、`camera_and_voice`、`obstacles_and_voice` 的现有路由，最终组合准入、巡检状态及运动接口。依赖通过 HTTP、进程、ROS 动作和运行文件跨边界。保留的历史适配器中仍有动态加载和共享状态，修改前先核对实际调用栈。

`ros_telemetry`、`control_validation`、`stop_integration` 等目录还包含阶段验证入口及仍被间接引用的组件。当前演示从根目录进入，禁止从目录名推断某个支持模块可删除。历史启动脚本先核对用途，再运行。日志、照片、报告和回执位于 `modules/session_launch/{logs,runs,reports,evidence}/`。


## 业务边界与维护入口

源码入口是当前正式演示的维护起点。历史验证入口与当前链共存时，先核对调用方再改动。

| 模块 | 职责与唯一维护入口 | 对外契约与数据所有权 | 上游 → 下游 | 测试入口与技术债 |
| --- | --- | --- | --- | --- |
| Bringup | [轮次管理](backend/round_session.py) 管理仿真启停、换轮和收栈 | 启停脚本与会话快照。拥有进程句柄、轮次状态和运行目录 | Workbench / CMD → 集成启动器与各进程 | `test_round_session`、启停语法。会话 HTTP 层仍读进程句柄和停止事件 |
| Navigation | [目标操作入口](modules/navigation_operator) 对接地图、路线预览、确认与执行 | Operator 请求、Nav2 action 与反馈。导航拥有路线及导航结果 | Patrol / 工作台 → Nav2 | 准入离线测试覆盖确认边界。ROS 执行待授权验收 |
| Mission Engine | [w260_manager.py](modules/mission_manager/src/w260_manager.py) 定义任务状态机 | 任务状态和导航驱动契约。引擎拥有 `stations_state` 与任务阶段 | Patrol → Navigation、Recovery | 现有 `modules/mission_manager/tools/test_w260_offline.py`。恢复子类仍写父类状态 |
| Patrol | [patrol_worker.py](modules/patrol_integration/integration/host/patrol_worker.py) 执行站点巡检和证据采集 | 任务回执、巡检阶段、观测窗口及巡检快照。工作线程产出活动事件 | Workbench → Mission Engine、Observation、Inventory、Reporting | `test_admission_integration`、`test_round_brief`。工作线程兼有任务与证据编排 |
| Perception | [w257_vision_node.py](modules/inventory_mapping/src/w257_vision_node.py) 产出视觉记录，场景规则核验箱体身份 | 相机与视觉记录，视觉节点拥有识别结果 | Simulation → Patrol、Inventory | 报告与货位离线回归覆盖下游。相机行为需单独仿真验收 |
| Inventory | [inventory.py](modules/station_observation/inventory.py) 提交站点观测与货位快照 | `inventory.json`、货位状态及货品绑定 | Patrol / Perception → Reporting、Workbench | `test_round_stock`、`test_round_brief`。区分任务快照和轮次台账 |
| Active Observation | [PatrolDriver.observe](modules/patrol_integration/integration/host/patrol_worker.py) 驱动正式补拍逻辑 | 观测结果和补拍回执。工作线程拥有本次窗口与回执 | Patrol → Perception、Inventory | W2.69 候选另有离线用例。正式窗口与备用动作仍在同一驱动类 |
| Recovery | [patrol_engine.py](modules/patrol_integration/integration/host/patrol_engine.py) 扩展导航失败和重新观测处理 | 恢复动作及结果。状态最终归 Mission Engine，恢复预算由引擎管理 | Mission Engine → Navigation、Patrol | 保留既有引擎回归。待用显式状态转换接口取代对子类父状态的直接写入 |
| Safety | [admission.py](modules/reporting/host/admission.py) 为工作台控制准入入口，Arbiter 及 STOP 走独立运行接口 | 准入回执、控制权、STOP 回执 | Workbench / Patrol → Arbiter、停止流程 | `test_admission_integration`、`test_gateway_binding`。准入仍读取 Workbench 内部状态 |
| Workbench | [serve_session.py](backend/serve_session.py) 为外层入口，内层由 [准入网关](modules/reporting/host/gateway_candidate.py) 装配 | HTTP、静态资源、会话快照与用户请求 | 浏览器 → Bringup、Safety、Patrol、Reporting | `test_gateway_binding`、`test_round_session`。仍有通用名导入和动态加载 |
| Reporting | [report_handoff.py](modules/reporting/host/report_handoff.py) 接收运行结果、整理报告 | 任务证据、报告与归档回执。报告层拥有最终报告，原始观测归生产者 | Bringup / Patrol → Workbench 历史查询 | `test_collector_handoff`。准入模块当前仍位于 reporting 目录 |
| Telemetry | [telemetry_collector.py](modules/ros_telemetry/workstreams/ros_telemetry/telemetry_collector.py) 产出采样 | ROS 只读采样和运行目录快照，UI 消费快照 | ROS / Patrol → Workbench | `test_gt_tail`、旧静态 HTTP 回归。阶段遥测仍保留独立 Workbench |

网关正式链现在显式传入 Handler 类与 Workbench 工厂。障碍网关为每个服务实例创建绑定类，再沿原 MRO 执行路由和守护线程。补检、相机语音和障碍的请求顺序、控制路径及锁仍沿用原实现。动态文件加载和 `sys.path` 暂留在互操作边界，抽离前需核对旧启动脚本与独立预览。

状态所有权按生产者登记。当前工作线程产出活动事件，Telemetry 与 Workbench 只做投影。W2.69.2 候选中的 `activity` 和 `nearby_used` 快照字段尚待集成，集成时统一从运行事件和 Mission Engine 恢复预算投影，避免在多个网关分别计算。顶层包静态导入图已核查无循环依赖；W2.71-03 已完成 13 个核心业务模块的唯一所有权锁定与非关键技术债封存，详见 [核心架构](docs/governance/W2.71-03/CORE_ARCHITECTURE.md)、[模块所有权](docs/governance/W2.71-03/CORE_MODULE_OWNERSHIP.md) 与 [暂缓技术债](docs/governance/W2.71-03/TECH_DEBT_DEFERRED.md)。

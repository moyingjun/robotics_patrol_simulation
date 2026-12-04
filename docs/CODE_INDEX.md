# 代码索引与答辩展示

运行演示从仓库根目录的 [start_demo.cmd](../start_demo.cmd) 开始。代码按实际运行职责存放，下面的链接直接打开原文件。

## 答辩速览

| 模块 | 一句话 | 展示入口 |
| --- | --- | --- |
| 启动与换轮 | 旧轮归档并停稳，新轮通过预检才允许巡检。 | [round_session.py](../backend/round_session.py) |
| 导航与巡检 | Nav2 把机器人带到观察位，任务层处理补拍、跳站与返航。 | [patrol_worker.py](../modules/patrol_integration/integration/host/patrol_worker.py) |
| 场景与识别 | 编辑下一轮摆放，相机用单 ArUco 和实际箱体颜色核验货箱。 | [round_stock.py](../modules/warehouse_scenarios/round_stock.py)、[warehouse_identity.py](../modules/warehouse_scenarios/warehouse_identity.py) |
| 报告与历史 | 每轮保留独立报告，写明货位结论、HOME 和停稳情况。 | [acceptance_brief.py](../modules/patrol_integration/integration/host/acceptance_brief.py) |

现场就讲一个例子：把蓝色 BIN-102 换到另一个货位，下一轮报告判为错放。下面的详细入口留给老师追问时查阅。

## 01 启动、工作台和轮次

| 打开文件 | 看哪里 | 讲什么 |
| --- | --- | --- |
| [start_demo.cmd](../start_demo.cmd)、[stop_demo.cmd](../stop_demo.cmd) | Windows 启停入口 | 答辩只需从这里启动和结束。 |
| [frontend/round-session.js](../frontend/round-session.js)、[frontend/workbench/index.html](../frontend/workbench/index.html) | 轮次面板和工作台页面 | 页面负责提交操作和显示状态。 |
| [backend/serve_session.py](../backend/serve_session.py) | `Handler` | 接收 HTTP 请求，提供前端资源与会话接口。 |
| [backend/round_session.py](../backend/round_session.py) | `rotate_locked()`、`close_round()`、`start_round()` | 旧轮停止归档、新轮初始化，通过预检才进入 READY。 |

## 02 仿真、货位和库存

| 打开文件 | 看哪里 | 讲什么 |
| --- | --- | --- |
| [warehouse_scenarios/world](../modules/warehouse_scenarios/world)、[models](../modules/warehouse_scenarios/models) | World 和货箱模型 | Gazebo 中的实际场景和货箱外观。 |
| [round_stock.py](../modules/warehouse_scenarios/round_stock.py)、[catalog.json](../modules/warehouse_scenarios/catalog.json) | `prepare_stock()` 与预期档案 | 移出、移入和替换生成下一轮场景，预期台账仍可用于核验实际错放。 |

## 03 定位、导航和动态障碍

| 打开文件 | 看哪里 | 讲什么 |
| --- | --- | --- |
| [Nav2 参数](../modules/inventory_mapping/config/nav2_params_w257_slam.yaml) | `NavfnPlanner`、`use_astar`、`MPPIController` | NavFn 全局规划使用 Dijkstra 扩展。MPPI 做局部预测和速度控制。 |
| [导航行为树](../modules/navigation_behavior/route.xml)、[动态障碍入口](../modules/patrol_integration/integration/host/w268_obstacle.py) | 目标执行与障碍实体入口 | 场景中的障碍由仿真传感器感知，导航使用更新后的代价地图。 |

## 04 巡检、视觉与补拍

| 打开文件 | 看哪里 | 讲什么 |
| --- | --- | --- |
| [patrol_engine.py](../modules/patrol_integration/integration/host/patrol_engine.py)、[patrol_worker.py](../modules/patrol_integration/integration/host/patrol_worker.py) | 巡检流程与 `_observe()` | 到站、拍摄、有限补拍、跳站与返航。已经确认的货位在补拍时保留。 |
| [task_evidence.py](../modules/patrol_integration/integration/host/task_evidence.py) | `select_window()`、`bind_inventory()` | 从观测时间窗内筛选符合站点位姿的帧，将观测绑定到具体任务。 |
| [warehouse_identity.py](../modules/warehouse_scenarios/warehouse_identity.py) | `category_color()`、`box_color()`、`verify()` | ArUco 确认箱子身份，左右箱体 HSV 取样确认颜色，再核对实际货位。 |

## 05 报告、历史和回归

| 打开文件 | 看哪里 | 讲什么 |
| --- | --- | --- |
| [acceptance_brief.py](../modules/patrol_integration/integration/host/acceptance_brief.py)、[report_handoff.py](../modules/reporting/host/report_handoff.py) | `brief()` 与归档交接 | 记录货位状态、跳站原因、HOME 和停稳情况。 |
| [轮次台账](../backend/round_ledger.py)、[归档兜底](../backend/archive_task_fallback.py) | 历史读取与 `recover()` | 用轮次与任务编号组织历史，保留可追溯的简报和照片。 |
| [换轮测试](../test_round_session.py)、[货品测试](../test_round_stock.py)、[报告兜底测试](../test_collector_handoff.py) | 定向回归 | 对应换轮、下一轮货品编辑、采集失败处理。 |

### 现场只展示三份代码时

先开 [视觉核验](../modules/warehouse_scenarios/warehouse_identity.py)，用错放箱说明身份、颜色、实际货位如何分别得出。接着打开 [巡检 Worker](../modules/patrol_integration/integration/host/patrol_worker.py) 讲遮挡后如何补拍。最后打开 [轮次管理](../backend/round_session.py)，讲安全收尾后如何启动下一轮。

[返回工程首页](../README.md) · [阅读模块职责与接口](../ARCHITECTURE.md)

# 仓储机器人仿真巡检 W2.68.3

在 Gazebo Harmonic 仿真仓库中，用 ROS 2 Jazzy、AMCL 和 Nav2 完成四个观察站的自动巡检。机器人用单个 ArUco 确定货箱身份，OpenCV 测量箱体实际颜色，再结合货位档案检查错放和错色。空置需要独立的空位标牌证据。

在已配置的 Windows/WSL 环境双击 `start_demo.cmd`，等本机工作台显示 READY 后预览并开始巡检。结束后可看简报、照片和历史，再选择场景开启下一轮。退出用 `stop_demo.cmd`，等候安全收栈。Linux 和 WSL 启动方法、依赖见 [安装说明](INSTALL.md)。

- [场景编辑和模块入口](W2.68.3_模块与发布.md)
- [工作台操作](README_演示.md)
- [轮次生命周期](ROUND_LIFECYCLE.md)
- [已知限制](KNOWN_ISSUES.md)
- [项目许可](LICENSE) 与 [第三方资源说明](indoor_patrol/warehouse/THIRD_PARTY.md)

轮次切换由后台重新初始化仿真和 ROS。编辑只改变下一轮 Gazebo 摆放。若移出货箱后的货位没有空位标牌，该货位等待复核。项目验证在 Gazebo 中执行。

## 按业务找源码

从 [代码索引与答辩展示](docs/CODE_INDEX.md) 可以直接打开各模块的入口文件，查看对应的实现和讲解重点。

`frontend/` 存放网页、静态资源和导览，`backend/` 存放工作台 API、轮次管理、台账和归档入口。`modules/` 存放 ROS 2、Gazebo、导航、巡检、识别和报告等业务实现。前后端继续通过既有 HTTP API 连接，由同一启动入口运行。

Windows 双击 `start_demo.cmd`，Linux 或 WSL 从仓库根目录执行 `python3 -B serve_session.py qr`。浏览器打开本机 8944 端口。详细依赖和启动方式见 [安装说明](INSTALL.md)。

| 业务 | 从这里开始 | 实现方式 |
| --- | --- | --- |
| 启动、预检、换轮 | [round_session.py](backend/round_session.py)、[启动集成](modules/session_launch) | 上一轮先停稳归档，新运行通过 HOME、导航和相机预检后进入 READY。 |
| Web 工作台和台账 | [网页](frontend/workbench)、[台账接口](backend/round_ledger.py) | 同一个工作台切换实时与历史轮次，按运行和任务编号读取数据。 |
| Gazebo 场景和货品 | [场景、模型和预期档案](modules/warehouse_scenarios)、[仿真启动](modules/simulation_standby) | 由场景文件定义实际摆放。下一轮货品编辑生成派生场景，预期档案独立保存。 |
| 地图、定位和导航 | [地图及 Nav2 参数](modules/inventory_mapping)、[目标操作](modules/navigation_operator)、[行为树](modules/navigation_behavior) | 根据地图和雷达定位，由 NavFn 规划全局路线，MPPI 更新局部速度。 |
| 巡检、补拍和安全停止 | [巡检集成](modules/patrol_integration/integration/host)、[任务执行器](modules/mission_manager) | 到站后按位姿和时间筛帧，保留已确认结果，只补拍待复核货位。 |
| 视觉识别 | [ArUco 与箱体颜色](modules/warehouse_scenarios/warehouse_identity.py)、[货位汇总](modules/inventory_mapping/src/w257_inventory.py) | ArUco ID 关联货箱；码两侧箱体区域做 HSV 颜色统计，再按档案核验。 |
| 报告与异常兜底 | [报告归档](modules/reporting)、[任务简报](modules/patrol_integration/integration/host/acceptance_brief.py) | 保存照片和观测结论，报告失败时生成任务简报。 |
| 定向测试 | [场景编辑](test_round_stock.py)、[连续轮次](test_round_session.py)、[报告兜底](test_collector_handoff.py) | 供修改对应模块后运行。 |

其他支持模块保留在 `modules/` 下，通过目录名区分用途。Nav2 上游补丁及许可位于 [packages/nav2](packages/nav2)。本地运行生成的证据、照片、日志和报告保存在 `modules/session_launch/`，由 Git 忽略。
阅读 [工程结构与模块职责](ARCHITECTURE.md)，了解浏览器请求、ROS 2 巡检和报告之间的数据流。

# 工程结构与模块职责

## 一次巡检如何运行

1. 浏览器通过 HTTP 提交操作并读取地图、相机和台账。
2. 工作台后端管理会话和轮次，向巡检接口提交已确认的任务。
3. 巡检执行器通过现有控制权和 Nav2 接口到达观察位。Gazebo 提供传感器和实际场景。
4. 视觉模块从符合站点位姿的照片提取身份和颜色，业务规则与预期档案比较。
5. 归档模块将观测和任务终态写入本轮证据，工作台通过历史接口读取。

## 按职责定位改动

| 位置 | 负责 | 对外使用的接口 |
| --- | --- | --- |
| `frontend/` | 页面、地图、相机、导览和历史交互 | 工作台 HTTP API 和静态资源 URL |
| `backend/` | 工作台 API、轮次编排、历史读模型与归档兜底入口 | HTTP、启动器和归档入口 |
| `modules/session_launch/`、`modules/simulation_standby/` | 启停、预检、Gazebo 与 ROS 2 运行环境 | 启动脚本、进程状态、预检和停止回执 |
| `modules/navigation_operator/`、`modules/inventory_mapping/`、`modules/navigation_behavior/` | 地图、定位、导航目标、Nav2 参数和行为树 | ROS 2 导航动作、TF 和代价地图 |
| `modules/patrol_integration/`、`modules/mission_manager/` | 巡检顺序、观测窗口、补检、返航和控制交接 | 巡检任务、导航动作结果与安全状态 |
| `modules/warehouse_scenarios/` | Gazebo World、货箱模型、预期货品目录及单码核验 | 派生场景及相机识别结果 |
| `modules/reporting/` | 运行证据汇总和归档报告 | 独立运行目录、任务简报和照片索引 |
| `packages/nav2/` | 上游 Nav2 覆盖层、版本说明和许可 | 构建与运行依赖 |

启动入口留在根目录。运行中生成的照片、台账、日志、报告和停止凭据在本地会话目录，由 Git 忽略。修改模型、参数或源码时使用对应模块的受版本管理文件。

模块按职责整理，ROS 2 运行和安装仍使用现有 Jazzy、Gazebo Harmonic 和 Nav2 环境。各模块沿用已集成的 Python、Bash 和 ROS 接口。

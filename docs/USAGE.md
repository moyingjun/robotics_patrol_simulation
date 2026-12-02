# 安装、操作与测试

> **开发状态** 这是公开开发基线。W2.67 最终三模式工作台、中文补检、动态障碍和最终 Collector 的真实统一集成仍在进行，完整答辩演示闭环尚未验收。欢迎通过 PR 持续完善。

## 环境

参考环境为 Ubuntu 24.04（Windows 11 用户可用 WSL2 与 WSLg）、ROS 2 Jazzy、Gazebo Harmonic、Nav2 1.3.13、SLAM Toolbox 2.8.5、ros_gz 1.0.24、Python 3.12 与 OpenCV 4.6。先按 [ROS 2 Jazzy 安装文档](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html) 配置官方软件源。以下安装命令使用 Jazzy 软件源当前可用的包版本。复现实验时记录实际安装版本。

```bash
sudo apt update
sudo apt install ros-jazzy-desktop ros-jazzy-navigation2 ros-jazzy-nav2-bringup \
  ros-jazzy-nav2-minimal-tb3-sim ros-jazzy-slam-toolbox ros-jazzy-ros-gz \
  ros-jazzy-ros-gz-image ros-jazzy-cv-bridge ros-jazzy-xacro \
  ros-jazzy-gz-transport-vendor ros-jazzy-gz-msgs-vendor \
  python3-opencv python3-numpy python3-yaml python3-pil python3-pytest
source /opt/ros/jazzy/setup.bash
python3 -c 'import cv2, yaml, cv_bridge, gz.transport13, gz.msgs10.image_pb2'
python3 indoor_patrol/warehouse/scripts/fetch_assets.py --check
python3 indoor_patrol/warehouse/scripts/map_context.py check
```

以上两项校验不启动仿真。场景资源来自固定版本，正常公开检出已包含所需资源。若有缺失，从仓库根目录运行 `python3 indoor_patrol/warehouse/scripts/fetch_assets.py` 可按清单补回，脚本拒绝覆盖内容不同的本地文件。默认 Gazebo 机器人 SDF 的网格由 `nav2_minimal_tb3_sim` 提供，已核对 SDF 引用。参考的旧派生 URDF 与已安装 Jazzy 包的默认 URDF 都使用旧网格路径，可能影响 RViz 的 RobotModel 渲染。本项目默认 Gazebo 模型和 TF 发布使用各自的入口。

## 保存地图导航与巡检

终端 A 从仓库根目录执行，保持终端运行。启动器选择本项目的 World、机器人和 Nav2 参数。

```bash
cd indoor_patrol/warehouse
NAV2_AUTOSTART=False bash scripts/start.sh navigation
```

终端 B 从同一仓库根目录执行。先等 Gazebo 开始发布时钟、激光和里程计，再运行准入脚本。脚本激活 AMCL，确认新鲜的 `map → base_link` 后激活导航。

```bash
cd indoor_patrol/warehouse
source /opt/ros/jazzy/setup.bash
python3 scripts/activate_after_sensors.py
bash scripts/start_console.sh
```

- 打开 `http://127.0.0.1:8765/`。选 A、B、C 和返回点，发起巡检。任务到点后获取相机画面，结果出现在「观察与处置」。遇到需要复核的观测，可重拍、登记异常后继续或结束。
- 切换到 `/#cabinet-panel` 查看货柜台账，使用 `/#cycle-panel` 查看场景、轮次与工单。空位、有货和未知各自显示。历史由本机运行生成，干净检出首次启动时没有既往记录。
- 停止当前巡检并确认机器人停稳后，在「人工接管」点击接管。按住页面方向按钮驱动，松开后检查零速，结束时退出手动控制。
- 从仓库目录运行 `bash scripts/tasks.sh list` 查看命名地点，运行 `bash scripts/tasks.sh plan --places A B C return` 只生成并保存结构化导航计划。从控制台和 CLI 二选一发送导航任务。
- 结束时先在页面取消任务并确认停稳。执行 `bash scripts/stop_console.sh` 关闭控制台。再用 `bash ../scripts/stop_launch.sh "$(cat logs/current_launch.pid)"` 关闭经 PID 和命令核对的仿真启动进程。

Laya 是可选的本机建议服务，控制台缺少该服务时显示不可用，异常和运动授权由已有程序规则处理。模型权重和凭证由使用者另行管理。现有 `inspection_decision.py` 内的外部建议适配属于可选接口。

## SLAM

关闭导航实例后，在自己的实验检出中进入 `indoor_patrol/warehouse`，运行 `bash scripts/start.sh mapping`。让机器人在仿真中巡视待建图区域，观察 RViz 中的 `/map`。建图完成后执行 `bash scripts/save_map.sh` 保存 PGM、YAML 和地图绑定。保存脚本会更新当前实验检出的地图，维护正式基线时保留正式地图原件。切回导航前关闭建图实例。这里描述的是仓库主线的建图入口，W2.66 在线 SLAM 导航的冻结工作流另有版本依赖。

## 中文巡检意图与任务管理

在仓库根目录运行以下命令可观察 Gitee 和 GitHub 共同分发的中文解析器输出。代码先识别方向、区域、层、货位和返航意图。实际工作台还需把意图绑定到场景目录，检查 Nav2 路径并由操作员确认。单独运行解析器不会发出运动命令。

```bash
PYTHONPATH=artifacts/w2_67_10:artifacts/w2_67_08R3/candidate_console \
  python3 -B -c 'from intent10 import parse; print(parse("巡检 A 区所有第二层货位，完成后返回 HOME").wire())'
```

W2.60 引擎完整保留所选源码，独立测试以模拟驱动覆盖导航重试、暂停、恢复和安全终态。公开候选的 8765 入口使用仓库主线自身的现场执行链。

## 离线测试

以下命令从仓库根目录执行。加载 ROS 安装环境只提供 Gazebo Python 消息类型，测试以离线夹具和模拟传输运行。

```bash
source /opt/ros/jazzy/setup.bash
PYTHONDONTWRITEBYTECODE=1 python3 -m pytest -p no:cacheprovider -q indoor_patrol/warehouse/tests
python3 -B artifacts/w2_60_patrol_manager/tools/test_w260_offline.py
```

- **LIVE** 是当前进程、传感器或动作的现场结果。
- **ARCHIVE** 是已保存的某次运行及其原始版本。
- **MOCK** 是用模拟接口或数据检查逻辑与交互。
- **OFFLINE** 是不启动完整仿真完成的代码、资源及测试检查。

PM-04 发布候选执行的是离线验证。W2.67-06R1 的 STOP 和续跑是对应版本的历史仿真验收。STOP 请求受理、任务状态 STOPPED、物理停稳分别取证。W2.67 工作台、当前动态障碍集成及实体手柄不在本候选的现场覆盖范围内。

## 常见问题

| 现象 | 检查方法 |
|---|---|
| 地图资源校验失败 | 确认 World、地图及对应的绑定记录来自同一版本，先看 `map_context.py check`。 |
| 8765 无法访问 | 查看本次控制台打印的 supervisor 日志目录，确认端口上有该实例，并在本机浏览器访问。 |
| 控制台先于机器人显示可访问 | HTTP 就绪只代表页面可访问。等页面相机、定位、导航和传感器状态均就绪再发任务。 |
| 无模型建议 | 查看页面模型状态。未安装可选模型时仍可按程序规则巡检和人工复查。 |
| Python 找不到 `gz` | 在同一终端加载 Jazzy 环境，并核对两个 Gazebo vendor 包。 |

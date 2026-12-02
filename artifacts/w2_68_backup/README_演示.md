# W2.68 安装与演示教程

适用于 `backup/w2.68-2026-12-03`。从网页下载时先切到该分支，再下载 ZIP。使用 Git 时可以执行以下任意一条命令。

```bash
git clone --branch backup/w2.68-2026-12-03 https://github.com/moyingjun/robotics_patrol_simulation.git
git clone --branch backup/w2.68-2026-12-03 https://gitee.com/Lion_0000FF/robotics_patrol_simulation.git
```

## 1. 环境准备

- Windows 入口使用 WSL 2 中名称为 `Ubuntu-24.04` 的发行版。先用 `wsl -l -v` 核对名称和版本。原生 Ubuntu 24.04 用户可尝试下述 Bash 入口，当前快照尚未在干净的原生 Ubuntu 安装上完成整轮验证。
- 仿真环境使用 Ubuntu 24.04 x86_64、ROS 2 Jazzy、Gazebo、ROS–Gazebo 桥接、Nav2、AMCL、地图服务、机器人描述和 Python 感知依赖。Python 需能导入 `rclpy`、`yaml` 和 `cv2`。检查 ROS 和 Gazebo 环境后再启动。
- 随附 Nav2 覆盖层供 Jazzy x86_64 环境使用。若提示覆盖层缺失、加载失败或未生效，查看 `packages` 内的覆盖层 README 及启动日志。覆盖层有对应的上游版本记录和补丁。
- 启动器使用 Linux 进程隔离。若系统限制用户命名空间或提示 `Operation not permitted`，先保留报错和系统版本。工作台并未配置为局域网服务，演示时使用本机地址。

```bash
source /opt/ros/jazzy/setup.bash
ros2 pkg prefix nav2_bringup
ros2 pkg prefix ros_gz_bridge
gz sim --help
python3 -c 'import rclpy, yaml, cv2'
```

这些命令用于快速检查，完整依赖仍以启动日志为准。先停止已有的仓库仿真实例，避免端口和资源冲突。

## 2. 启动与场景

Windows PowerShell，从仓库根目录运行：

```powershell
cd artifacts/w2_68_backup
.\start_demo.cmd baseline
```

Ubuntu Bash，从仓库根目录运行：

```bash
cd artifacts/w2_68_backup
bash artifacts/w2_67_22/run_integrated.sh stack-only baseline
```

等待终端显示 `LIVE_READY`，保留终端窗口。在浏览器打开 `http://127.0.0.1:8944/`。如果修改了端口，以启动行打印的 URL 为准。

| 场景参数 | 用途 |
| --- | --- |
| `baseline` | 先验证四站巡检、HOME 和报告。 |
| `qr` | 展示十个货箱的 QR 标签、批次和 A/B/C/D 色标。 |
| `qr-anomaly` | 将 BIN-101 的色标设置为紫色，检查能否识别出预期蓝色与实际紫色的差异。 |
| `qr-backup` | 用挡板遮挡一个标签，观察备用视角流程。建议先只选 A1。 |

切换场景前先停止当前运行。

## 3. 基础巡检

1. 切换到「自动巡检」，检查工作台实时连接和地图上的机器人位置。
2. 选中 A1、A2、B1、B2，点击「预览完整路线」。检查各段路线和 HOME 返航。
3. 点击「确认并开始巡检」，观察到站状态、相机、货位观测和库存结果。
4. 回到 HOME 后检查任务状态和速度。需要停下时点击工作台「STOP」。人工驾驶从「人工驾驶」入口进入，地图左下方显示 WASD 提示。切回自动模式后以当前任务状态为准，尤其留意是可以继续还是需要重新预览。
5. 在另一个终端执行停止入口，等待启动窗口完成收尾并打印报告结果。

Windows 停止：`.stop_demo.cmd`。Ubuntu 停止：`bash artifacts/w2_67_22/request_stop.sh`。两者均在 `artifacts/w2_68_backup` 目录执行。完整归档通常位于 `artifacts/w2_67_22/reports/<run_id>/`，打开其中的 `report_zh.md`，如有归档观测照片则在同目录 `photos/`。

## 4. 放置和移除障碍

在工作台选择「地图定点障碍 → 地图选点」，点通道空地并确认。历史实跑使用过 A1 至 A2 通道约 `(2.65, -0.60)` 米的地图坐标。实际能否放置还取决于当前机器人位置、地图数据和安全状态。点地图上的障碍或使用面板的移除按钮清除它。

先在静止状态做放置、移除和重新预览。在基础巡检已跑通的环境中，可再测试 A2 航段期间的放置。观察实体、雷达、代价地图和规划结果。该快照的障碍流程按单实例实现。

## 5. 智能巡检（可选）

配置兼容 Anthropic Messages 的服务。启动器读取 `ANTHROPIC_BASE_URL`、`ANTHROPIC_API_KEY` 或 `ANTHROPIC_AUTH_TOKEN`，以及 `ANTHROPIC_DEFAULT_HAIKU_MODEL` 或 `ANTHROPIC_DEFAULT_SONNET_MODEL`。通过本机环境变量提供，不要写入仓库。配置服务地址时按服务商说明填写基础地址。

在「智能自主巡检」输入例如「检查办公用品和常温食品货架」，点击生成路线。文字会发给配置的模型，工作台再通过 Nav2 计算路线。核对观察站和路线后手动确认执行。没有模型服务时使用基础巡检入口。

## 6. 收集复现信息

记录分支、提交号、场景参数、运行 ID、启动提示、失败段和障碍坐标。排查时先看 `artifacts/w2_67_22/logs/<run_id>/stage.log`（若存在），再看 `artifacts/w2_67_22/runs/<run_id>/` 下的 `proof.json`、`cleanup.json`、`control/` 和各组件日志。分享问题时可摘录相关行，避免贴出凭据或私有模型地址。

进一步见[版本说明与已知问题](VERSION.md)。

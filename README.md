# 仓储机器人仿真巡检

使用 ROS 2 Jazzy、Gazebo Harmonic 和 Nav2 完成仓库四站自动巡检。工作台展示地图、机器人和任务状态。机器人用 ArUco 识别货箱身份，用 OpenCV 核对箱体颜色，并区分异常与待复核货位。任务完成后可查看简报、证据照片和历史记录。

在已配置的 Windows/WSL 环境双击 `start_demo.cmd`，或在 Ubuntu 24.04 / WSL 的仓库根目录执行 `python3 -B serve_session.py qr`。打开 `http://127.0.0.1:8944/`，等待 READY 后预览并开始巡检。使用 `stop_demo.cmd` 或 `bash stop_session.sh` 请求停止，等安全收栈后再关窗口。

- [安装与依赖](INSTALL.md)
- [演示步骤](README_演示.md)与[轮次说明](ROUND_LIFECYCLE.md)
- [项目地图与模块依赖](ARCHITECTURE.md)
- [开发、测试和发布流程](DEVELOPMENT_WORKFLOW.md)
- [项目状态与路线图](PROJECT_STATUS.md)
- [项目许可](LICENSE)、[第三方来源和许可](indoor_patrol/warehouse/THIRD_PARTY.md)

## 仿真画面

[查看以前留存的 Gazebo 静态巡检画面](docs/demo/static-simulation.md)

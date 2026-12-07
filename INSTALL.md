# 安装与运行

已验证环境为 Windows 11 与 WSL2 Ubuntu 24.04 x86_64，仿真使用 ROS 2 Jazzy、Gazebo Harmonic、Nav2、AMCL 和 OpenCV。先按 ROS 2 官方 Jazzy Ubuntu deb 安装指南配置软件源。已有 ROS 2 Jazzy 的 Ubuntu 或 WSL 终端可安装以下依赖。

```bash
sudo apt update
sudo apt install ros-jazzy-desktop ros-jazzy-ros-gz ros-jazzy-navigation2 \
  ros-jazzy-nav2-bringup ros-jazzy-slam-toolbox ros-jazzy-turtlebot3-description \
  ros-jazzy-xacro ros-jazzy-cv-bridge python3-opencv python3-numpy python3-scipy \
  python3-yaml iproute2 util-linux curl
```

本项目使用 OpenCV ArUco 模块。预检方式为 `python3 -c 'import cv2; assert hasattr(cv2, "aruco")'`。Nav2 覆盖包保存在 `packages/nav2`，启动器优先检查已安装项目覆盖层，再按 `prepare.sh` 安装随仓库提供的 x86_64 构建。其上游修订、差异源码与许可随包提供。仿真使用本机回环端口和用户、挂载及网络命名空间。环境应支持启动器调用的 `unshare -Urnm`。

通过 Windows 双击 `start_demo.cmd`，或在 Ubuntu/WSL 中从根目录执行 `python3 -B serve_session.py qr`。打开本地工作台 `http://127.0.0.1:8944/`。默认使用标准 QR 场景。用 `stop_demo.cmd` 或 `bash stop_session.sh` 安全停止。等控制台完成收尾再关闭启动窗口。

在 Ubuntu 24.04 或 WSL 从根目录执行 `python3 -B -m unittest discover` 进行离线回归。只验证启动入口时运行 `python3 -B serve_session.py --help`。运行中的日志、证据与报告见 [项目地图](ARCHITECTURE.md)。Gazebo 启动和完整巡检需在已安装依赖的仿真环境内验收。

- [ROS 2 Jazzy Ubuntu 安装](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html)
- [项目演示说明](README_演示.md)

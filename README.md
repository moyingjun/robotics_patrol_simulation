# 仓储机器人仿真巡检 W2.68.3

在 Gazebo Harmonic 仿真仓库中，用 ROS 2 Jazzy、AMCL 和 Nav2 完成四个观察站的自动巡检。机器人用单个 ArUco 确定货箱身份，OpenCV 测量箱体实际颜色，再结合货位档案检查错放和错色。空置需要独立的空位标牌证据。

在已配置的 Windows/WSL 环境双击 `start_demo.cmd`，等本机工作台显示 READY 后预览并开始巡检。结束后可看简报、照片和历史，再选择场景开启下一轮。退出用 `stop_demo.cmd`，等候安全收栈。Linux 和 WSL 启动方法、依赖见 [安装说明](INSTALL.md)。

- [场景编辑和模块入口](W2.68.3_模块与发布.md)
- [工作台操作](README_演示.md)
- [轮次生命周期](ROUND_LIFECYCLE.md)
- [已知限制](KNOWN_ISSUES.md)
- [项目许可](LICENSE) 与 [第三方资源说明](indoor_patrol/warehouse/THIRD_PARTY.md)

轮次切换由后台重新初始化仿真和 ROS。编辑只改变下一轮 Gazebo 摆放。若移出货箱后的货位没有空位标牌，该货位等待复核。项目验证在 Gazebo 中执行。

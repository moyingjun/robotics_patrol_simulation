# C6 ROS 2 遥测验证报告

日期为 2026-11-30，时区为 Asia/Shanghai。环境为 WSL Ubuntu 24.04、ROS 2 Jazzy、Fast DDS、ROS 域 198。测试使用独立网络和挂载命名空间、独立 `/dev/shm` 和 Gazebo partition。采集器验证涵盖真实 C5 Nav2/AMCL 仿真栈、独立 SLAM Toolbox 仿真栈和 ROS 原生消息测试。

Nav2 验证复用了 C5-R1 已生成的场景、机器人、Nav2 参数和发布 remapping。临时副本中的 launch 引用指向测试临时目录，桥接配置仅保留 Gazebo → ROS 方向。独立 SLAM 验证由测试装置配置和激活 SLAM Toolbox，以便观察实际生命周期转换。两轮 Gazebo 测试均未启动巡检或仲裁器。所有代码和证据均位于 C6 交付目录。

## 真实接口与发布频率

以下频率由订阅端的墙钟接收间隔估计。配置频率与实测频率都保留，启动延迟、仿真实时因子和发布行为会影响实测结果。

| 话题 | 实测样本与频率 | 依据 |
| --- | --- | --- |
| `/scan` | Nav2 110 条，4.62 Hz。SLAM 84 条，4.97 Hz。 | `LaserScan`，frame 为 `base_scan`。 |
| `/odom` | Nav2 614 条，25.74 Hz。SLAM 463 条，27.63 Hz。 | `Odometry`，frame 为 `odom`。 |
| `/tf` | Nav2 1,011 条，42.4 Hz。SLAM 1,460 条，87.23 Hz。 | 多发布者汇总。收到 `map→odom` 和 `odom→base_footprint`。 |
| `/tf_static` | 两种模式各收到 1 条耐久 TF 数组。 | 含 `base_footprint→base_link`、`base_link→base_scan`。 |
| `/global_costmap/costmap` | 11 条，0.59 Hz。 | Nav2 配置发布频率 1 Hz。标准栅格和 `costmap_raw` 均收到。 |
| `/local_costmap/costmap` | 29 条，1.52 Hz。 | Nav2 配置发布频率 2 Hz。标准栅格和 `costmap_raw` 均收到。 |
| `/map` | Map Server 观测 1 条，162×122。SLAM Toolbox 观测 3 条，0.20 Hz，161×121。 | 两种模式都验证了 `RELIABLE + TRANSIENT_LOCAL` 迟加入取样。 |
| `/slam_toolbox/transition_event` 和 `/pose` | 采集器记录真实 `active` 转换，以及一次启动时的 SLAM Pose。Pose 静置后按阈值标为 `STALE`。 | SLAM lifecycle 类型与原始 Pose 类型均在图中确认。 |
| `/optimal_trajectory` | 空闲 C5 栈端点已发现。独立测试中直接调用同一已安装 MPPI 插件，采集器收到实际 `nav_msgs/msg/Path`。 | 见下文 MPPI 实报文验证。 |
| `/w213a/executed_plan` | 空闲时 0 条，发布端点为 `/planner_server`。 | `/plan` 的发布端点为 `/route_server`。本次试验未发送规划或导航目标。 |
| 导航 / 安全 / 运动 | Nav2 和 Collision Monitor 生命周期事件已收到。空闲 `GoalStatusArray`、`CollisionMonitorState` 和 `/cmd_vel` 链端点均无样本。 | 独立 DDS 测试验证这些消息的转换。现有 Arbiter 无结构化 ROS 状态话题。 |

## 十项验收

| 验收项 | 结果 | 证据 |
| --- | --- | --- |
| 1. 消息类型 | 通过 | 真实发布端点类型核验。真实 DDS 类型错配返回 `NOT_AVAILABLE`，无错误订阅。 |
| 2. QoS | 通过 | 真实 Map Server、静态 TF 和 SLAM 地图的可靠耐久迟加入。DDS 夹具复现 Best Effort LaserScan 及 Reliable 恢复。 |
| 3. TF 时间戳 | 通过 | 两种模拟栈的 `pose` 时间戳等于已收到的 Odom stamp。DDS 夹具验证 10 s 与 14 s 的 TF 在 12 s 插值并组合静态边，15 s 在 TF 覆盖前不产生新 pose。 |
| 4. LaserScan | 通过 | 真实扫描保留 `base_scan`、角增量和扫描长度。DDS 样本验证负角度、有限距离和三类非有限值。 |
| 5. 地图坐标 | 通过 | 真实地图格心双向转换。DDS 样本验证 90° origin yaw、平移、分辨率、地图越界和 int8/uint8 解码。 |
| 6. 过期 | 通过 | 在线但停止发布的扫描进入 `STALE/sample_expired`。SLAM 起始 Pose 静置后也进入 `STALE`。 |
| 7. run 隔离 | 通过 | 同对象切换 run 清空事件、快照、序号和 TF，拒绝 DDS 中旧的耐久地图和静态 TF。关闭后以相同新 ID 恢复时边界仍生效。 |
| 8. 缓存上限 | 通过 | DDS 测试验证超大输入丢弃、三条事件容量、按序淘汰、零条读取和快照独立副本。实跑窗口持续淘汰旧事件。 |
| 9. 断线恢复 | 通过 | 删除真实 DDS 扫描 publisher 后观测到断线，重新创建不同 QoS 的 publisher 后自动恢复并收到新样本。 |
| 10. 零运动指令 | 通过 | 两个仿真、DDS 测试均验证采集节点无 publishers、clients、services。Gazebo 测试桥接仅单向传感。MPPI 独立测试的计算返回值直接丢弃，图中运动 publisher 与 Action service 数量均为零。 |

## MPPI 实报文

独立 C++ 消息测试加载 ROS Jazzy 的 MPPI 1.3.13 插件和 C5-R1 的 FollowPath 参数。插件在内存 costmap 上计算轨迹，返回的 Twist 直接丢弃。采集器收到 12 条 `/optimal_trajectory` 原生 Path，最后一条含 56 个 Pose，frame 为 `map`。按 ROS header stamp 估计为 16.76 Hz。插件的逐 Pose stamp 为 0，采集器保留原值。ROS 图验证没有运动 publisher 或 Action service，测试进程退出码为 0。

真实 C5 空闲运行期间未测到在途规划或碰撞状态报文。全局 Path、Action 状态、碰撞状态和速度状态转换均经过本轮的原生 DDS 消息测试。Arbiter 的结构化状态仍为 `NOT_AVAILABLE`。生产环境中的应用流程由 Claude 集成阶段验证。

## 复现和日志

在本目录运行以下命令。测试模式 `mppi` 使用已安装的 CMake 和 C++ 编译器，采集器运行时仅依赖 Python 与 ROS 2。

```bash
bash test_live.sh nav
bash test_live.sh slam
bash test_live.sh fixture
bash test_live.sh mppi
sha256sum -c SHA256SUMS.txt
```

- [真实 Nav2/AMCL 与 ROS 图](logs/live-nav.log)
- [真实 SLAM Toolbox 与 ROS 图](logs/live-slam.log)
- [真实 MPPI 插件的轨迹 DDS 测试](logs/live-mppi.log)
- [7 项原生 DDS 自动测试](logs/dds-tests.log)
- [部署参数、配置来源和安装版本](logs/interface-evidence.log)

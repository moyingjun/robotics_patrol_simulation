# 第三方来源与许可

| 项目 | 纳入范围与许可 |
|---|---|
| AWS RoboMaker Small Warehouse World | AWS 仓储模型。保留 [AWS 原始许可证](../indoor_patrol/warehouse/licenses/AWS-original.txt)。上游 [AWS 固定许可来源](https://github.com/aws-robotics/aws-robomaker-small-warehouse-world/blob/ee0af733315e78432408c3cd98d378ecee5f767c/LICENSE)。 |
| ROS 2 AMR Blueprint | 仅纳入清单选定的仓储模型及固定来源。保留 [Blueprint MIT 声明](../indoor_patrol/warehouse/licenses/blueprint-MIT.txt)。公开清单列出固定提交以及保留文件的 Git blob SHA-1，便于校验。上游 [Blueprint 固定版本](https://github.com/homerquan/ros2-amr-blueprint/tree/94983bcb493a4a766510d68c2e3ae049871f5304)。 |
| Nav2 / Nav2 Minimal TurtleBot Simulation | Jazzy Nav2 参数源、机器人 URDF 和 SDF 的上游使用 Apache-2.0。保留 [Apache-2.0 许可副本](../indoor_patrol/warehouse/licenses/Apache-2.0.txt)。Gazebo SDF 使用已安装包中的网格。旧 URDF 供对照，使用边界见[运行指南](USAGE.md)。项目派生 URDF 校准了雷达 TF，SDF 增加 RGB 相机及仿真传感器配置，Nav2 参数按仓库地图和规划流程调整。上游 [Nav2](https://github.com/ros-navigation/navigation2/blob/jazzy/LICENSE) · [Minimal TurtleBot Simulation](https://index.ros.org/p/nav2_minimal_tb3_sim/)。 |
| ROS 2、Gazebo、OpenCV 及模型服务 | 使用系统包或独立服务，适用各自许可。候选不附带模型权重、虚拟环境、二进制 overlay 或账号配置。 |

仓库布局、工作台、货位及任务实现使用项目许可。地面标识是本项目生成的栅格纹理，候选仅带纹理。

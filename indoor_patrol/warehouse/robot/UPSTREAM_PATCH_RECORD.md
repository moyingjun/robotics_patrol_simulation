# 上游补丁记录 — turtlebot3_waffle.urdf（项目维护副本）

## 来源

| 项 | 值 |
|---|---|
| 上游文件 | `/opt/ros/jazzy/share/nav2_minimal_tb3_sim/urdf/turtlebot3_waffle.urdf`（ROS 2 Jazzy 包 `nav2_minimal_tb3_sim`，**未修改**） |
| 上游 SHA256 | `a999d957b95c226646a15f1ed38f2cf14554919ea417172f461077a8fc6e878e` |
| 本副本 | `indoor_patrol/warehouse/robot/turtlebot3_waffle.urdf`（项目维护，供 robot_state_publisher 加载） |
| 副本 SHA256 | `8dea8ed35d4bd60658a42ec7279d1e13b93d2790b59ece611f5bd138042d79b2` |
| 修改轮次 | W2.43-B-R2（2026-11-12），依据 W2.43-B-R1 调查批准（ChatGPT 审阅） |

## 补丁（全量 diff，仅 1 行）

```diff
205c205
<     <origin xyz="-0.064 0 0.122" rpy="0 0 0"/>
---
>     <origin xyz="-0.064 0 0.150" rpy="0 0 0"/>
```

位置：`camera_joint` 之前、`base_link → base_scan` 固定关节的 `<origin>`。

## 修改原因

W2.43-B-R1 已证明（`artifacts/w2_43b_r1_sensor_audit/reports/W2_43B_R1_REPORT.md` §1）：

- Gazebo 雷达传感器实际测量原点（LaserScan `world_pose` 直读）：模型系 `(−0.064, 0, 0.15)`；
- 上游 URDF 声明 `base_link→base_scan z=0.122`，TF 将扫描数据声明在低 **2.8 cm** 的帧上；
- 两者同源于上游 `nav2_minimal_tb3_sim` 内部 URDF/SDF 定义不一致（SDF `sensor pose z=0.15` 为数据权威）。

修复方向：**TF 对齐数据真值**（与 LiDAR 同源问题的同一原则）。R1 派生 URDF 复测已验证该单行修改
可使 `base_footprint→base_scan z=0.16` 与世界系传感器坐标一致。

## 维护约定

- 上游包升级后需重新核对该差异（上游可能已修复）；重新生成本副本时保留此记录并更新哈希。
- 本文件与副本同目录存放；派生 spawn SDF 由生产 xacro 经 xacro 展开生成，与此 URDF 无耦合。

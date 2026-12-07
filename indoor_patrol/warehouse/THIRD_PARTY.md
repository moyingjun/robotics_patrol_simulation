# 资源来源与自己的工作边界

## 固定的资源版本

- 资源镜像：`https://github.com/homerquan/ros2-amr-blueprint`
- 提交：`94983bcb493a4a766510d68c2e3ae049871f5304`，2026-08-23。
- 仅提取 warehouse 模型、原仓库世界参考文件与许可，没有引入 Docker、Zenoh、数据库、语言模型或其完整导航系统。
- 原始资产：`https://github.com/aws-robotics/aws-robomaker-small-warehouse-world/tree/ros2`
- 原始许可来源提交：`ee0af733315e78432408c3cd98d378ecee5f767c`。AWS 仓库已归档；本项目不使用其旧 Gazebo Classic 启动流程。

## 第三方文件清单（发布仓库）

| 文件 / 目录 | 来源 | 许可 | 本项目改动 |
|---|---|---|---|
| `indoor_patrol/warehouse/assets/aws/models/aws_robomaker_warehouse_*`（13 个模型，清单 94 项） | AWS RoboMaker small warehouse（经 blueprint 镜像固定提交 `94983bcb…`） | AWS 原许可（MIT 式），见 `licenses/AWS-original.txt` | 未改；由 `scripts/fetch_assets.py` 按清单下载，**不随 Git 分发**；`worlds/warehouse.sdf.xacro` 引用其中 5 个模型（该世界为历史冻结世界，非 W2.68.3 运行世界） |
| `indoor_patrol/warehouse/upstream/warehouse_world.source.sdf.xacro` | 同上（上游参考世界） | 同上 | 未改；随 Git 分发，仅作对照，不用于运行 |
| `indoor_patrol/warehouse/licenses/blueprint-MIT.txt` | `homerquan/ros2-amr-blueprint` | MIT（Copyright 2021-2024 Sebastian Castro） | 原样保留 |
| `indoor_patrol/warehouse/licenses/AWS-original.txt` | 上游 AWS 许可正文 | AWS 原许可 | 与上游逐字节一致（927 B，SHA-256 `ef47b4ae…`） |
| `indoor_patrol/warehouse/robot/turtlebot3_waffle.urdf` | `nav2_minimal_tb3_sim`（ROS 2 Jazzy） | Apache-2.0 | 1 行：`base_link→base_scan` z 0.122→0.150（`robot/UPSTREAM_PATCH_RECORD.md`） |
| `indoor_patrol/warehouse/robot/gz_waffle.original.sdf.xacro` | `nav2_minimal_tb3_sim/urdf/gz_waffle.sdf.xacro` | Apache-2.0 | 未改（保存上游副本） |
| `indoor_patrol/warehouse/robot/gz_waffle_rgb.sdf.xacro` | 上者派生 | Apache-2.0 | 增加巡检相机、传感器与参数；单行注释中的证据路径随重组改为 `modules/…` |
| `indoor_patrol/warehouse/config/mapper_params.original.yaml` | SLAM Toolbox 上游示例参数 | Apache-2.0 | 保存副本（运行参数另行派生） |
| `packages/nav2/` | `ros-navigation/navigation2` 上游提交 `f4108e5b…` | LGPL-2.1-or-later / Apache-2.0 / BSD-3-Clause（见包内 `LICENSE`） | 覆盖层补丁 + 新增源码 + x86_64 构建产物 |
| `indoor_patrol/warehouse/assets/warehouse_signage/`、`assets/inspection_labels/` | 本项目生成（PIL 栅格纹理） | 本项目 | 字形来自系统 DejaVu Sans Bold；未复制字体文件。DejaVu 字体许可不随本仓库分发 |

`assets_manifest.json` 固定每个第三方文件的路径、字节数和 Git blob SHA-1；`scripts/fetch_assets.py` 按固定提交下载并校验，不跟随 main 更新，也不覆盖内容不同的已有文件。

## 本例自己的设计和集成

- 18×12 米三排六组货架布局、收发区、通道、返回区、命名目标与路线。
- 参数化世界生成、尺寸检查、标识纹理、平面布局图与地图绑定检查。
- 在现有 Nav2 启动基础上建立独立仓库配置，保留旧原型。
- 复用上一级项目自己的任务计划和执行客户端，新增目录选择接口。
- 编写复现步骤、实际运行记录和失败说明。

地面文字标识由本例用系统 DejaVu 字体生成栅格纹理，未复制字体文件。截图来自 Gazebo 固定概览相机的实际渲染；它不是机器人视觉检测结果。

## 成熟算法来源

- Nav2 / Simple Commander：`https://github.com/ros-navigation/navigation2/tree/jazzy`
- Nav2 巡检示例：`nav2_simple_commander/nav2_simple_commander/demo_inspection.py`
- SLAM Toolbox：`https://github.com/SteveMacenski/slam_toolbox/tree/2.8.5`
- 时间戳行为核对：该版本 `src/slam_toolbox_common.cpp` 的 `publishTransformLoop`。
- Gazebo Harmonic 资源机制：`https://gazebosim.org/api/sim/8/resources.html`

论文应区分第三方资产、官方算法与自己的配置／任务／实验设计；不将资源下载、模型组合或 API 调用描述成自行训练了模型、发明了规划算法。

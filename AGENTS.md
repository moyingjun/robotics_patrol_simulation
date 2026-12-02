# 智能仓储巡检机器人 — 工程工作须知（AGENTS.md）

> 本文件供所有 AI 编程工具（Pi / Codex / OpenCode 等）自动加载。请先读完再动手。

## 工程定位

- **毕业设计**：基于 ROS 2 Jazzy + Gazebo + SLAM Toolbox + AMCL + Nav2 的智能仓储巡检机器人（TurtleBot3 Waffle）。
- **本地生产工作区是唯一生产工程目录。公开 Git 检出用于开发与发布**。在 Windows 或 WSL 中均基于当前工程定位资源，保持工程原位。
- 主工程：`indoor_patrol/warehouse`。

## 本地工程资料

以下是生产工作区的内部交接或历史证据。公开维护从根目录 README 开始，公开版本的复现不依赖这些文件。

- `PROJECT_REENTRY_20261107.md` — 项目重入说明
- `W2_41_HANDOFF.md` — W2.41 交接说明（背景、历史进度、执行边界、交付标准）
- `artifacts/w2_39_scene_candidate/reports/W2_39_REPORT.md` — 候选场景设计与建模工具取舍
- `artifacts/w2_40_w239_slam/W2_40_REPORT.md` — 真实 SLAM/Nav2 验收与遗留问题

## 资产纪律（重要）

**生产资产，任何情况下禁止修改：**

- `indoor_patrol/warehouse/worlds/warehouse.sdf.xacro`
- `indoor_patrol/warehouse/maps/warehouse.{yaml,pgm}`
- `indoor_patrol/warehouse/config/nav2_params.yaml`
- `indoor_patrol/warehouse/robot/gz_waffle_rgb.sdf.xacro`

**历史验收资产，只读：**

- `artifacts/w2_39_scene_candidate/`（scene_layout.yaml 是布局数据源，build_scene.py 生成 SDF）
- `artifacts/w2_40_w239_slam/`（含 SHA256 清单，勿重写历史证据）

以下历史目录仅在生产工作区保留。只有需要留存新的验收证据或冻结产物时，才为其使用独立的 `artifacts/w2_XX_*/` 目录。候选场景与生产场景严格区分。

## 关键技术事实（勿重复验证）

- 雷达安装高度 0.271 m < 货架底座 0.40 m → 货架对 2D 雷达是实心面，**货架内部 unknown 是正常现象**。
- W2.40 地图坐标关系：**`map = world + (7.2, 4.6)`**（slam_toolbox 把 map 原点锚在 spawn）。
- Nav2：`robot_radius: 0.22`、`inflation_radius: 0.7`、`track_unknown_space: true`。安全约束不为"让数字好看"而关闭；优先从场景几何解决问题。
- W2.40 量化结论：23/23 建图航段、HOME↔RECEIVING 导航 PASS、定位偏差 0.106 m；遗留北侧死角、A/C 北段立面未观测、0.95 m 窄通道未进入、完整巡检未闭合。

## Git 与公开协作

- 正式稳定分支为 `main`。GitHub（`origin`）负责公开开发、Fork 和 PR 审查。Gitee（`gitee`）是公开镜像，由用户手动同步核准版本。在 GitHub 正式版本合并后，从 Gitee 的 `master` 建立发布快照分支，核对核准文件内容，在发布记录写明 GitHub 版本及 commit ID。两端保留各自的历史、根 LICENSE 和提交 ID。
- Codex 可读 Git 状态、历史、跟踪范围与远端信息，可按任务修改文件、测试并准备精确提交清单。日常从正式 GitHub `main` 建立功能分支，保留未提交改动。只修改任务所需文件，检查差异并运行受影响的测试，再准备 PR。远端配置有冲突时只报告现状和建议。
- 远端写操作由用户本人手动执行，包括任何分支或标签的推送、PR 的创建／合并、Release 发布、平台权限和保护规则修改、远端删除。用户授予的本地开发权限仅用于本地工作。仅在本地提交已获授权时创建 Commit。发布时更新版本和变更记录。
- 保持历史可追溯。禁止重写历史、强制推送、`git reset --hard`、`git clean -fdx`、`git add .`，以及未经确认的批量 `git rm --cached`。公开提交从精确清单选择，并核查暂存区。密钥、Token、认证配置与个人凭证留在本机。

## 提交准备

每次准备提交时，在当前任务中一次给出文件清单及原因、`git diff --stat`、关键差异、测试实况、大文件和凭证风险、Commit Message、建议的手动推送命令及 PR 标题与描述。仓库尚无提交时，用变更前后文件的 `git diff --no-index` 统计本次差异。推送命令应列明历史、对象格式和目标分支前提。该检查只在准备提交时触发，日常收尾仍按下节办理。

## 默认收尾

日常文档、局部修复和模块任务按改动范围检查，结束时在当前对话或任务里说明实际改动、验证结果和仍需跟进的问题。默认不新建任务目录、结束报告、审计或 SHA256。架构、安全控制、数据迁移或正式发布时提高验证强度，保留与结论直接对应的原始记录。只有正式交付包、受影响的冻结资产或明确要求保留完整性的传输才计算新摘要。证据注明 LIVE、ARCHIVE、MOCK 或 OFFLINE。生产工作区另有本地验证与留证制度，公开项目遵循本节。

## 工作方式期望

- 自主阅读真实工程、自主判断、比较方案后选优，主动发现设计缺陷并提出可实施的解法。
- 不机械执行冗长清单，不重复已完成的验证，不堆砌管理文档。
- 报告重点写**设计决策与依据**；结论明确区分：已实现 / 已静态验证 / 待 Gazebo 验证 / 待真实 SLAM·Nav2 验证。
- 重视性价比，不引入无必要的依赖与工具。

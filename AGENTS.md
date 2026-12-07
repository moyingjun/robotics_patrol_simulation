# 仓储机器人开发规则（所有 Agent 强制遵循）

1. **先读状态再开工**：开始任何任务前必须先阅读 [PROJECT_STATUS.md](PROJECT_STATUS.md) 与 [项目地图](ARCHITECTURE.md)，核对当前分支、HEAD、版本及冻结范围。
2. **唯一正式源码路径**：唯一正式工作目录为现有 `C:\Users\moyingjun\Documents\ChatGPT\robotics_patrol_simulation_github`（GitHub `main` 为主线，Gitee `master` 为发布镜像），在同一目录内按短期功能分支开发。
3. **禁止自行选择历史版本**：不得以任何历史 W2.xxx 目录或 D 盘归档/候选（如 W2.69.1/W2.69.2）作为开发基线，历史证据永久留在 Git 外。
4. **禁止创建平行工程**：严禁新建第二套项目根目录、完整工程副本、日常独立 worktree 或 `w2_71_xxx` 类平行源码目录。
5. **禁止重复实现已有业务模块**：修改前先核对 [W2.71 架构基线](docs/governance/W2.71-00_ARCHITECTURE_BASELINE.md) 中的唯一正式实现所有者；禁止为兼容旧入口复制整套后端或前端。
6. **修改后同步文档**：改动代码或治理状态后，必须同步更新受影响的入口文档与状态记录，保留他人的未提交修改。
7. **必须报告测试证据**：执行 [开发流程](DEVELOPMENT_WORKFLOW.md) 中的适用检查，报告实际运行的命令、结果与覆盖范围。
8. **严格区分验证等级**：所有结论必须明确区分 `PASS`、`PARTIAL`、`BLOCKED`、`NOT_TESTED`（以及源码确认 vs 实测通过），禁止将部分验证包装为全量通过。
9. **严禁擅自扩大任务范围**：业务边界调整、冻结生产能力（W2.60 状态机、W2.67 Arbiter/STOP、Readiness、Nav2/Costmap/Collision Monitor、动态障碍、补检、主动观测、Evidence Collector）修改、Git 提交/推送/Tag 及 Gazebo/ROS 2 启动均须当前任务明确授权。
10. **兼顾长期可维护性**：不得只为完成眼前任务而引入新的 `sys.path` 补丁、通用名冲突、运行时类替换或重复资产；每一轮改动都应让工程更清晰、更易由人类开发者接手。

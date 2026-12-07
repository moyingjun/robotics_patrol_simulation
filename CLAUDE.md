# Claude Code 与多 Agent 接手入口

开始任何任务前，**必须先阅读 [PROJECT_STATUS.md](PROJECT_STATUS.md) 并严格遵守 [AGENTS.md](AGENTS.md)**（10 条规则适用于 Claude Code、Codex、Antigravity 及所有开发工具）。

核心约束速查：
- 唯一正式工程：`robotics_patrol_simulation_github`；禁止新建平行工程、克隆、日常 worktree 或自选历史版本。
- 唯一架构入口：[项目地图](ARCHITECTURE.md)、[W2.71 架构基线与重构路线](docs/governance/W2.71-00_ARCHITECTURE_BASELINE.md) 与 [开发流程](DEVELOPMENT_WORKFLOW.md)。
- 禁止重复实现已有业务模块；严禁擅自扩大任务范围、修改冻结安全/导航生产逻辑或未经授权提交/推送/启动仿真。
- 交付时必须同步更新相关文档、附真实测试证据，并严格区分 `PASS` / `PARTIAL` / `BLOCKED` / `NOT_TESTED`。

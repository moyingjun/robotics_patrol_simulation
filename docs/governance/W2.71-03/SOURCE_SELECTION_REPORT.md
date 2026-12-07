# W2.71-03：正式实现选型与历史候选评审报告

## 一、选型原则

严格遵循 CTO 四条铁律：**最近稳定版本优先 ＞ 真实 LIVE 运行证据优先 ＞ 已接入正式启动链优先 ＞ 仅吸收产品实际需要模块**。文件修改时间最新不等于最可靠。

## 二、为什么以当前 `robotics_patrol_simulation_github` (`main` `e17b792` + W2.70/W2.71) 为唯一正式基线

1. **完整接入正式启动链**：从 `start_demo.cmd` / `serve_session.py` 到 `run_integrated.sh`、`gateway_candidate.py`、`patrol_backend.py`、`w260_manager.py`、`w257_vision_node.py`、`report_handoff.py` 全部打通且已通过 W2.68.3 真实发布验证。
2. **安全与归档边界完整**：已具备显式网关装配、Readiness 准入锁顺序保护、STOP 独立链、只读归档写阻断及 54 项自动化离线回归。
3. **无 C 盘历史目录耦合**：三批历史运行证据已全部 `SOURCE_RELEASED`，正式入口 100% 脱离旧 C 盘目录。

## 三、历史候选差异评审结论（不整目录吸收）

| 候选 | 保存位置 | 已有证据等级 | 评审结论 | 原因与下一步 |
| --- | --- | --- | --- | --- |
| **W2.69.2 可靠性收尾候选** | `D:\毕业设计_归档\W2.70\w2_69_2_reliability_closeout` | 离线 28 项通过 + 完整恢复演练 PASS；**未在正式树完成 LIVE 验收** | **值得下一阶段按差异清单吸收** | 包含 `activity`、`nearby_used` 快照字段、近旁恢复上限与 F8 分类改进；须按差异映射到共享 `patrol_backend.py` 与 `patrol_engine.py`，禁止整目录覆盖。 |
| **W2.69.1 主动观测候选** | `D:\毕业设计_归档\W2.70\w2_69_1_nav_active_obs` | 离线 36 项通过；**未完成备用观察 `NO_GAIN`/STOP 实测** | **延后至 W2.69.2 之后按需差异吸收** | 部分改进已被 W2.69.2 覆盖或细化，须在调查 A1 相机 `raw=0` 与授权 Gazebo 实测时结合评审。 |
| **W2.67 各阶段候选（`control_validation`、`ros_telemetry/integration`、`stop_probe` 等）** | 正式仓旧阶段目录 + D 盘归档 | 阶段验证已完成，正式能力已收敛至 13 个核心模块 | **不再吸收，登记退役/只读** | 17 项零差异文件已收敛为薄转发，其余仅作阶段参考，不再投入维护成本。 |

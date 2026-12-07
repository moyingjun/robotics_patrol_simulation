# W2.71-03：明确暂缓的非关键技术债清单（停止过度治理）

根据 CTO 最新决策（**不再追求全仓技术债清零，优先让核心产品架构稳定运转并恢复产品功能研发**），以下非关键技术债明确登记为 **`DEFERRED`**，不再在 W2.71 治理阶段继续投入时间：

1. **非核心与阶段目录中的 139 处 `sys.path` 修改**：
   - `backend/` 正式启动层已清零（`0`）；剩余 139 处分布在内部 `modules/*` 兄弟导入（57 处）、独立工具（29 处）、阶段探针（38 处）与测试（15 处）。由 `tools/check_import_architecture.py` 棘轮锁死上限禁止新增，后续仅在顺手修改对应业务文件时机会性清理。
2. **W2.71-01 遗留的 5 项 `__file__` 依赖重复文件**：
   - `modules/ros_telemetry/integration/host/{c5_arbiter,c5_stage,c6_obstacle_agent,c6_stage}.py` 与 `modules/control_validation/live.py`（关联冻结 Arbiter 或独立验收环境），维持原状不强行改造。
3. **4 处 Arbiter 关联动态加载器与 1 处独立预览加载器**：
   - `c5_stage.py`、`c6_stage.py`、`w267_16_stage.py`、`w267_17_b_stage.py` 与 `preview_workbench.py`，保留原实现不触碰冻结初始化顺序。
4. **`src/warehouse_patrol/` 物理目录大搬迁**：
   - 当前仓库根命名空间包（`backend.*`、`modules.*`、`tools.*`）已满足 5 分钟定位与零循环要求，不再为形式整齐执行 300+ 文件物理搬迁。
5. **7 份阶段 `app.js` 演进快照与 `telemetry_backend.py`**：
   - 已明确标记非正式入口、不再维护，暂留只读不强行删除，避免破坏旧验收脚本。
6. **两处历史只读包装器的 `Handler.do_POST` 补丁**：
   - `control_checks/w260_readonly.py` 与 `mission_ui_support/readonly10.py`，不进入正式启动链，暂不处理。

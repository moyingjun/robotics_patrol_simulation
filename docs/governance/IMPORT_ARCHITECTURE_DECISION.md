# ADR：W2.71 Python 统一包结构决策记录

**状态**：`ACCEPTED`（W2.71-02 生效） ｜ **适用范围**：`robotics_patrol_simulation_github`

## 1. 背景与约束

全仓 385 个正式 Python 文件存在 143 处 `sys.path` 修改与 19 处非 shim `spec_from_file_location` 动态加载。选型必须同时兼容：
- Windows 原生 Python 3.11 + CMD 启动器（`start_demo.cmd`）
- Ubuntu 24.04 WSL + Bash 启动器（`run_integrated.sh`、`stop_session.sh`）
- 根目录 `python3 -B -m unittest discover` 离线回归与独立子进程启动
- ROS 2 Jazzy Python 节点与运行目录/配置文件相对定位
- **禁止在 P2 阶段进行大规模文件移动**（避免破坏冻结的导航、Arbiter、STOP、Readiness 启动链）。

## 2. 候选方案对比

| 方案 | 优点 | 缺点与风险 | 结论 |
| --- | --- | --- | --- |
| **方案 A：直接迁入 `src/warehouse_patrol/`** | 标准现代 Python 布局 | 需一次性移动 300+ 文件，会破坏全部 Bash/CMD 启动器、ROS 2 入口与 143 处相对路径 | **暂缓**（作为 P4/P5 后长期终态） |
| **方案 B：`pyproject.toml` 强制可编辑安装（`pip install -e .`）** | 支持任意目录直接导入 | Windows 与 WSL 需双端维护虚拟环境，容易与 ROS 2 系统 Python 冲突，增加新人部署门槛 | **不作为强制前提** |
| **方案 C：保持现状继续用 `sys.path.insert`** | 零改造 | 隐式加载顺序依赖、通用名（`server`/`backend`）遮蔽、IDE 无法跳转 | **否决** |
| **方案 D：仓库根命名空间包（`backend.*` + `modules.<domain>.*` + `tools.*`）+ 增量棘轮门禁** | **零文件移动**、天然支持 Python 3 命名空间包、Windows/WSL/CMD/Bash/ROS 2 全兼容、可逐批安全消除 `sys.path` | 过渡期路径较长（如 `modules.warehouse_scenarios.round_stock`） | **采纳（P2 正式标准）** |

## 3. 决策结论

1. **P2 阶段唯一包导入标准**：以仓库根为 `PYTHONPATH` / 启动工作目录基准，统一使用显式包路径 `backend.*`、`modules.<domain>.*`、`tools.*`（禁止新增 `sys.path.insert/append` 或顶层短名导入）。
2. **增量棘轮门禁**：通过 [check_import_architecture.py](../../tools/check_import_architecture.py) 强制执行：
   - 顶层包静态循环依赖 **= 0**；
   - `backend/` 目录 `sys.path` 修改 **= 0**；
   - 全仓 `sys.path` 修改总数 **≤ 当前棘轮上限（139）**，每完成一批迁移同步下调上限；
   - 非 shim 动态文件加载总数 **≤ 21**（当前实测 `19`）。
3. **长期演进路径**：待 P2/P3 完成核心模块兄弟导入解耦与状态接口抽象后，再按需评估是否将稳定生产模块收口至 `src/warehouse_patrol/`。

# W2.71-03：测试与基线核验报告

**核验时间**：2026-12-08 ｜ **仓库基线**：`governance/w2.70` / `e17b792`（暂存区为空）

| 测试项 | 结论 | 实测命令与结果 |
| --- | --- | --- |
| 全量 Ubuntu 24.04 WSL 离线单元测试 | **PASS** | `python3 -B -m unittest discover`：**54 / 54 PASS**（覆盖准入、网关显式装配、旧静态 HTTP、报告归档写隔离、轮次会话、库存台账、GT 尾读、W2.60 路径隔离、迁移工具 9 项、17/17 Shim 核对、跨目录与带空格路径子进程导入） |
| 增量导入架构棘轮门禁 | **PASS** | `python3 -B tools/check_import_architecture.py`：`status=PASS`，`sys_path_count=139 (<=139)`，`backend_sys_path_count=0`，`non_shim_dyn_loaders=19 (<=21)`，`static_pkg_cycles=[]` |
| 统一启动入口与 Bash 脚本语法 | **PASS** | `python3 -B serve_session.py --help` 退出码 `0`；`bash -n` 核验 `run_integrated.sh`、`stop_session.sh`、`request_stop.sh` 全部通过 |
| 32 个核心运行文件 SHA256 基线 | **PASS** | 已生成 [SHA256SUMS](SHA256SUMS)（32 条，0 缺失） |
| Gazebo / ROS 2 / Nav2 / 相机 / STOP 真实仿真 | **NOT_TESTED** | 按本轮边界禁止启动仿真，真机/仿真结论沿用 W2.68.3 历史发布证据；待获授权后针对 W2.69.2 与 A1 `raw=0` 开展专项 LIVE 验收 |

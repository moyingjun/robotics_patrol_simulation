# W2.68.2 仓储巡检工作台

在配置了 Ubuntu-24.04 WSL、ROS 2 Jazzy、Gazebo Harmonic 和项目 Nav2 overlay 的 Windows 上，双击 `start_demo.cmd`。浏览器自动打开工作台，入口为 [本地工作台](http://127.0.0.1:8944/)。

1. 等待页面显示 READY。启动期间会显示仿真初始化和预检状态。
2. 选择「任务 → 自动巡检」，保留四个观察站，预览路线并确认开始巡检。
3. 任务完成后查看顶部简报，或在「结果 → 任务结果」打开详细结果。
4. 选择下一轮场景，点击「开启下一轮」。保留当前浏览器标签页及启动窗口。后台收栈、归档并初始化新运行。
5. 页面恢复 READY 后再次预览并开始。点击「观测台账与历史报告」可打开各轮的任务结果。在任务内展开货位查看证据照片、标记身份和实测箱体颜色。
6. 正常运行中可使用工作台的 STOP。换轮中可使用「STOP · 安全收栈」。演示结束双击 `stop_demo.cmd`，等待启动窗口完成收尾。

| 场景 | 实际配置 |
| --- | --- |
| 标准正确摆放 | 标准单 ArUco 世界 |
| 错色预设 | BIN-101 的分类颜色变为紫色 |
| 视野遮挡预设 | 复用候选的标签遮挡世界 |
| 轻量随机 | 改变 1～2 个有货货位的货箱颜色，可输入整数种子复现 |

随机结果保存在本轮 `derived/round_scene.json`。使用同一候选版本、场景与种子可复现变化。换轮失败时页面保留失败原因和历史。安全收栈已确认时可以重新选择场景发起换轮。

## 本机文件

- `modules/session_launch/runs/<run_id>/tasks/<task_id>/` 保存每个任务的事实证据、照片和验收简报。
- `modules/session_launch/reports/<run_id>/report_zh.md` 是收栈后生成的综合报告。
- Collector 生成失败时，`runs/<run_id>/collector_fallback/report_zh.md` 保存兜底结果和失败原因。
- `modules/session_launch/logs/<run_id>/` 保存启动、STOP 和收栈回执。浏览器实测见 `acceptance/`。


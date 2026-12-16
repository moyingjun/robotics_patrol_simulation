# E1：仿真定位数据复核

- [定位估计序列](estimates.csv)：来自同一运行的定位遥测 proof/pose 记录，stamp_ns 为仿真时间戳（纳秒），x/y 为 map 坐标（米）。
- [Gazebo 真值序列](ground_truth.csv)：sec/nsec 为仿真时间戳，x/y 为尚未转换的 world 坐标（米）。
- [任务开始、结束与观察窗口](../task/engine_summary.json)
- [复算脚本](verify_position.py) 和 [复算结果](result.json)

在本附件根目录用 Python 3.9 或更新版本运行（无第三方依赖）：

    python E1/position/verify_position.py E1/task/engine_summary.json E1/position/estimates.csv E1/position/ground_truth.csv

脚本限 E1 的坐标与配置。真值 x 加 2.60 m 转到 map 坐标系；定位按时间戳去重；在相邻真值样本间隔不超过 40 ms 时线性插值。1049 个配对，平面均方根差约 19.65 mm，最大差约 40.13 mm。仅代表该次仿真定位估计与真值的差异。

# v0.0 纯循迹 + 赛道里程/航向采集版

专用于无障碍纯循迹采集赛道几何特征（特别是终点前 U 形大弯的里程与航向签名）：

- **关闭避障**：`VISION_AVOIDANCE_ENABLE = 0U`，全程纯循迹（保留视觉前瞻控速与 MaixCAM2 持续录图）；
- **累计编码器遥测**：每 `100 ms` 串口输出 `encL`、`encR`（自起跑累计脉冲）与 `ms`，配合 `tools/fit_track_map.py` 拟合三次跑圈的 2D 赛道轨迹与 U 形大弯位置。

烧录命令：`python3 tools/flash_version.py 0.0`
监控录图：`python3 tools/monitor_line_follow.py --scenario map`
拟合分析：`python3 tools/fit_track_map.py vision_run_frames/run_1 vision_run_frames/run_2 vision_run_frames/run_3`

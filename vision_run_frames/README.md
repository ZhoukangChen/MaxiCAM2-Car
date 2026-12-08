# 最近一次下地实测帧与遥测目录

本目录用于保存**最近一次**下地实测中拍摄的所有视觉帧和对应遥测日志，方便逐帧复盘视觉辅助循迹（10 行前瞻曲率、前瞻控速、状态机切换与异常定位）。

## 自动清空规则

- 为节省磁盘空间，**只保留上一次实测的数据**。
- 每次启动新一次录制（MaixCAM2 端 `maix_vision_uart4_v2.py --record-dir /tmp/last_run_frames` 或本机拉取同步 `tools/monitor_line_follow.py --sync-frames`）时，会自动清空旧的 `frame_*.jpg`、`*.csv` 和 `*.log`，再重新记录本次的所有帧。

## 目录内文件说明（运行后生成，已由 `.gitignore` 忽略）

- `frame_000001.jpg` ...：MaixCAM2 逐帧保存的带 10 行扫描点、曲率连线与 OSD 标注的实测图。
- `vision_frames.csv`：MaixCAM2 每帧对应的结构化记录（时间、帧号 `seq`、识别点数 `pts`、`flags`、`curve_hint`、`confidence`、10 个扫描点坐标）。
- `nucleo_telemetry.csv`：NUCLEO 串口解析后的结构化遥测表（时间、状态、八路探头、`pos`、`conf`、左右 PWM、`visOk`、`visFresh`、`visCurve`、`visBase`）。
- `nucleo_raw.log`：NUCLEO 原始串口日志与格式化实时输出。

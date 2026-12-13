# v3.0.1 连续平滑画弧 + 对接训练版相机（v3.5）

基于 `v3.0`（`v2.1`），实现两项核心升级：

1. **真正连续平滑画弧直到找到黑线**：
   - 移除 `STATE_AVOID_TURN_OUT` 和 `STATE_AVOID_REJOIN` 中途切开环视觉的拉扯，改用纯编码器闭环正弦弧 + `ARC_SLEW_STEP = 80‰/25ms` 斜坡限幅 + `p=400..750` 线性平滑降速，彻底消除“一顿一顿的多边形画弧”。
   - `STATE_AVOID_REJOIN` 移除超时中断，持续平滑画弧回切直到车底八路检测到黑线（`1..6` 路）。
2. **无缝对接训练版相机（`v3.5` + `model_v34.json` + `gold_v34.py`）**：
   - `VISION_OBS_MIN_WIDTH_PCT` 调整为 `12%`、`VISION_OBS_CONFIRM_SAMPLES = 2` 适配训练版紧致障碍框；
   - 支持 `VISION_FLAG_WARN`（`0x20`）在 `<= 42 cm` 提前平滑降速至 `480‰`，`VISION_FLAG_OBS_VALID`（`0x02`）在 `<= 36 cm` 触发平滑画弧。

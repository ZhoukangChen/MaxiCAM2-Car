# v3.0.3 抬高内轮保底，实现真正向前滑行画弧

基于 `v3.0.2`（`AVOID_SIN_MAX_DIFF_TICKS = 850`，`AVOID_SIN_TOTAL_TICKS = 6200`，对接训练版 `v3.5` 相机）：

- `encoder_drive_diff()`：内轮 PWM 保底由 `150‰` 抬高至 `320‰`，差速修正限幅 `±260`，`AVOID_SIN_BASE_PWM` 提至 `620‰`，确保绕弧全程双轮向前滑行而非单轮卡滞原地旋转。
- `encoder_drive_ratio()`（`AVOID_REJOIN`）：内轮比例由 `40%` 提至 `58%`，保底 PWM 由 `120‰` 提至 `300‰`，基准 `580‰`。
- 移除 `encoder.c` 内部重复的 `motor_drive_signed()`，统一由 `arc_drive_smooth()` 做斜坡平滑输出。

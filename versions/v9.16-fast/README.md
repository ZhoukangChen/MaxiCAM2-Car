# v9.16-fast 固件说明

- 来源：由 `versions/v9.15-fast` 派生
- 本版改动（修终点单帧锁刹 + 绕行/急弯提速）：
  1. **终点锁刹**：保留 `>=5` 路黑防 U 形弯误停，将 `LINE_FINISH_T_CONFIRM_SAMPLES` 改为 **`1U`**（单帧立刻锁刹，防止 `750‰` 掠过 2 cm 终点线漏检）；同时因提速后预计 16 s 内到达，将 `FINISH_APPROACH_AFTER_MS` 设为 **`15000U`（15 s）**。
  2. **绕行提速**：`AVOID_SIN_BASE_PWM` / `AVOID_SIN_REJOIN_END_PWM` 由 `600` 提至 **`680`**；回线 `450‰` 保护窗微调至 **`260 ms`** 减少冲出倒车耗时。
  3. **急弯提速**：`VISION_SHARP_CURVE_BASE_DUTY_PERMILLE` 由 `750U` 提至 **`820U`**（终点区仍保持 `750‰`）。
- 验证状态：已编译（待烧录与赛道实测）

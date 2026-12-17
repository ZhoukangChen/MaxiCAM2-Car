# v9.15-fast 固件说明

- 来源：由 `versions/v9.14-fast` 派生（保持 16 s 终点区、急弯门槛 `7`、`>=5` 路黑连续 2 帧终点确认、强咬线分段 PD、直道 1000‰、急弯 750‰、绕行 600‰、触发距离 28 cm 不变）
- 本版改动（低风险提速三件套）：
  1. 起步加速斜坡 `MOTOR_START_RAMP_DURATION_MS`：`900U` → **`450U`**（450 ms）；
  2. 障碍预警收窄提速：`VISION_OBS_WARN_DIST_CM` `42U` → **`36U`**，`VISION_OBS_WARN_BASE_DUTY_PERMILLE` `500U` → **`650U`**；
  3. 出弯/回线提速更快：`VISION_SPEED_SLEW_STEP_PERMILLE` `70U` → **`100U`**，回线 `450‰` 保护窗从 `300 ms` 缩至 **`200 ms`**。
- 验证状态：已编译（待烧录与赛道实测）

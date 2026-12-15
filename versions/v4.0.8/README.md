# v4.0.8 直道 800‰ + 绕行 400‰ + 绕行距离增至 7200

基于 `v4.0.7`（保留 `v4.0.7` 原档不动）：

1. **直道占空比提至 `800‰`**（`VISION_STRAIGHT_BASE_DUTY_PERMILLE`: `750U -> 800U`）。
2. **绕行占空比降至 `400‰`**（`AVOID_SIN_BASE_PWM = 400`、`AVOID_ARC_REJOIN_PWM = 400`，内轮保底同步适配至 `220‰ / 200‰`，确保 `400‰` 下仍双轮向前平滑画弧）。
3. **绕行距离略增**：`AVOID_SIN_TOTAL_TICKS` 由 `6700` 增至 `7200`（`AVOID_SIN_TIMEOUT_MS` 同步放宽至 `5500 ms` 适配慢速绕行）。

# v0.0.1 慢速纯循迹路线采集版（480‰ / 520‰ / 400‰ + 12 s 终点检测）

基于 `v0.0`（保留 `v0.0` 原档不动）：

- 全程降速以增大终点 T 抓线窗口并进一步减小打滑：`MOTOR_BASE_DUTY_PERMILLE = 480U`、`VISION_STRAIGHT_BASE_DUTY_PERMILLE = 520U`、`VISION_SHARP_CURVE_BASE_DUTY_PERMILLE = 400U`；
- `FINISH_APPROACH_AFTER_MS` 降至 `12000U`（12 s 后开启终点检测），确保慢速纯循迹稳稳刹停在终点 T。

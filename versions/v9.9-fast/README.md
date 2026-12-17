# v9.9-fast 固件说明

- 来源：由 `versions/v9.8-fast` 派生（保持强咬线分段 PD、回线 600‰ 无缝衔接、直道 1000‰、急弯 750‰、障碍预警 500‰、绕行 600‰、17 s 终点区 750‰、触发距离 28 cm 不变）
- 本版改动（修复末尾 U 形弯误判终点停机）：
  - `FINISH_APPROACH_MIN_RAW_BLACK` 与 `VISION_FINISH_T_SENSOR_MIN_RAW_BLACK` 由 `4U` 回调至 `5U`；
  - `LINE_FINISH_T_CONFIRM_SAMPLES` 由 `1U`（单帧）回调至 `2U`（连续 2 帧 / 50 ms 确认），过滤 U 形急弯斜压黑线的单帧 4 路黑误触发。
- 验证状态：已编译（待烧录与赛道实测）

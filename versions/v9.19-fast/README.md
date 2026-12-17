# v9.19-fast 固件说明

- 来源：由 `versions/v9.18-fast` 派生（保持 `AVOID_OVERSHOOT` 250 ms、终点区 15 s / `600‰`、`>=5` 路黑单帧锁刹、`1200 ms` 绕障后终点冷却、强咬线分段 PD、直道 1000‰、急弯 750‰、绕行 600‰ 不变）
- 本版改动：
  - `AVOID_REJOIN_VIS_CONF_MIN` 由 `40U` 降至 **`15U`**（仍要求 `VISION_FLAG_LINE_VALID` 过滤地面字），防止斜角回线时因视觉置信度略低（如 `visConf = 21`）而拒收真黑线冲出赛道。
- 验证状态：已编译（待烧录与赛道实测）

# v8.6 基于 v8.5：整个绕行全程恒定 500‰

基于 `v8.5`（保留 `v8.5` 原档不动，轨迹与兜底逻辑完全不变）：

- `AVOID_SIN_BASE_PWM = 500`、`AVOID_SIN_REJOIN_END_PWM = 500`，整个绕行全程恒速 `500‰`。

烧录命令：`python3 tools/flash_version.py 8.6`

# v9.3-fast 高速冲分版：恢复 850 幅度 + 绕行 600‰ + 预警 500‰

基于 `v9.2-fast`（保留 `v9.2-fast` 原档不动）：

- `AVOID_SIN_MAX_DIFF_TICKS`：`567 -> 850`（恢复原绕行幅度）；
- `AVOID_SIN_BASE_PWM` / `AVOID_SIN_REJOIN_END_PWM`：`750 -> 600‰`；
- `VISION_OBS_WARN_BASE_DUTY_PERMILLE`：`600 -> 500‰`；
- 保留直道 `1000‰`、急弯 `750‰`、`28 cm` 触发、`18 s` 终点区 `750‰` 与 `>= 4` 路黑单帧锁刹。
- **一键烧录**：`python3 tools/flash_version.py 9.3-fast`

# v8.5 基于 v8.4：绕行整体速度降低一档（580‰ -> 400‰）

基于 `v8.4`（保留 `v8.4` 原档不动，轨迹与兜底逻辑完全不变）：

- 绕出占空比 `AVOID_SIN_BASE_PWM`：`680 -> 580‰`；
- 回线占空比 `AVOID_SIN_REJOIN_END_PWM`：`460 -> 400‰`（过弧顶 `p=450..750` 线性平滑过渡）。

烧录命令：`python3 tools/flash_version.py 8.5`

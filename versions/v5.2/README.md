# v5.2 25 cm 触发 + 增大绕行角度与距离

基于 `v5.1`（不停车直接绕 + 垂直冲出急停后退原地同向旋转兜底，保留 `v5.1` 原档不动）：

- `VISION_OBS_TRIGGER_DIST_CM`：`22U -> 25U`；
- `AVOID_SIN_MAX_DIFF_TICKS`：`850 -> 920`（绕行角度约 +8%）；
- `AVOID_SIN_TOTAL_TICKS`：`6200 -> 6800`（绕行距离约 +10%）。

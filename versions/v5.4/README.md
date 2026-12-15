# v5.4 基于 v5.1 纯连续平滑画弧（22 cm 触发 / 680‰ 速度 / 7800 长弦长）

基于 `v5.1`（保留 `v5.1` 原档不动）：

1. **触发距离保持 `22 cm`**（`VISION_OBS_TRIGGER_DIST_CM = 22U`，`AVOID_SIN_BRAKE_MS = 0U` 不停车直接绕）。
2. **略微提升绕行速度**：`AVOID_SIN_BASE_PWM` 由 `620` 提至 `680`，全程恒速平滑，不再在 `p=400` 处人为降速。
3. **拉长沿赛道方向的弦长且全程 100% 纯平滑画弧**：`AVOID_SIN_TOTAL_TICKS` 由 `6200` 拉长至 `7800`（`AVOID_SIN_MAX_DIFF_TICKS = 850` 不变），并且**彻底移除 `p>=750` 切换 `AVOID_REJOIN` 控制器与 `encoder_reset_segment()` 的跳变**——触碰回黑线之前全程只跑同一个 `encoder_drive_diff` + `arc_drive_smooth` 连续弧线，没有任何非平滑画弧动作。

# v3.6.10-a100 放宽近距贴边起绕与超时兜底

基于 v3.6.9（`AVOID_PASS_TICKS = 1479`，约 `17 cm`，`ARC_PERCENT = 100`）：

1. `EDGE_MIN_CM` 由 `15U` 放宽至 `10U`，避免弯后急刹停稳在 `12–14 cm` 时被贴边复核拒门外。
2. `STATE_OBS_BRAKE` 超时（`1600 ms`）不再锁死 `FAULT_OBS`，改为按已知方向直接起绕（无方向时默认左绕）。

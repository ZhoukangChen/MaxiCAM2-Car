# v3.6.11-a100 基于 v3.6.7 全面移除非硬件停机锁死

基于 `v3.6.7-a100`（完整保留 `15 cm` 侧面通过段 `AVOID_PASS_TICKS = 1305` 与 `ARC_PERCENT = 100`），移除全部 6 处非硬件停机锁死：

1. 运行中视觉偶发掉帧不进 `FAULT_VISION`，自动降级纯八路循线；`READY` 仅在视觉新鲜且确有近障时拦截起跑。
2. 起点 T 期间不因 `obs.stop` 锁死 `FAULT_OBS`。
3. `EDGE_MIN_CM` 由 `15U` 放宽至 `10U`，且 `STATE_OBS_BRAKE` 超时不锁死 `FAULT_OBS`，按已知方向直接起绕。
4. `STATE_AVOID_TURN_OUT` 超时不锁死 `FAULT_OBS`，平滑转入 `STATE_AVOID_REJOIN`。
5. `STATE_AVOID_REJOIN` 扫线超时不锁死 `FAULT_LINE`，持续低速交替扫线直到重捕黑线。
6. `STATE_FOLLOW` 丢线超时不锁死 `FAULT_LINE`，持续低速交替扫线直到重捕黑线。

保留 I²C 硬件故障保护（`FAULT_SENSOR`）、手动按 B1 急停（`ABORTED`）与终点 T 正常锁刹（`FINISHED`）。

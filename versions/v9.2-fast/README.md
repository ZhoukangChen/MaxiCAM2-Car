# v9.2-fast 高速冲分版：18 s 终点区 + 28 cm 触发 + 弧度缩至 2/3

基于 `v9.1-fast`（保留 `v9.1-fast` 原档不动）：

- `FINISH_APPROACH_AFTER_MS`：`18000 ms`（18 s 后进入终点区，保持 `750‰`、`>=4` 路黑单帧锁刹且仍允许避障）；
- `VISION_OBS_TRIGGER_DIST_CM`：`28 cm`；
- `AVOID_SIN_MAX_DIFF_TICKS`：`850 -> 567`（绕行弧度缩为原来的 `2/3`）。
- **一键烧录**：`python3 tools/flash_version.py 9.2-fast`

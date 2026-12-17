# v9.1-fast 高速冲分版：终点状态 750‰ + 放宽终点线检测门槛

基于 `v9.0-fast`（保留 `v9.0-fast` 原档不动）：

- **终点状态速度**：`FINISH_APPROACH_BASE_DUTY_PERMILLE` 由 `600‰` 提至 **`750‰`**；
- **放宽终点线检测门槛**（适配 `750‰` 高速冲线不漏检）：
  - `FINISH_APPROACH_MIN_RAW_BLACK`：`5 -> 4` 路黑；
  - `VISION_FINISH_T_SENSOR_MIN_RAW_BLACK`：`5 -> 4` 路黑；
  - `LINE_FINISH_T_CONFIRM_SAMPLES`：`2 -> 1` 帧（进入终点区后压到 `>=4` 路黑单帧立即锁刹）。
- **一键烧录**：`python3 tools/flash_version.py 9.1-fast`

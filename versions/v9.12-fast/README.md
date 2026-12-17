# v9.12-fast 固件说明

- 来源：由 `versions/v9.0-fast` 派生
- 本版改动：
  - 将 `LINE_SHARP_CURVE_ERR_THRESHOLD` 由 `6` 回调回 **`7`**，让 `|err| = 6` 走平滑分段 PD 而不是硬切急弯大差速，消除末尾 U 形弯左右乒乓摆头；其余参数不变。
- 验证状态：已编译（待烧录与赛道实测）

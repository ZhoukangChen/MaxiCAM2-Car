# 循迹避障固件归档：v2.0（编码器闭环正弦绕障 + 黑线参照选边 + 弯道斜入终点锁刹）

- **归档日期**：2026-12-11
- **NUCLEO 固件产物**：`build/nucleo_line_follow_v1.bin`（`11112 B`，SHA-256：`0ba44ddd2ff1a4e4ddf0712efc7b1461bc9a96ca92d945606c43a0781518db3d`）
- **配套 MaixCAM2 视觉快照**：`maix_vision_uart4_v2_snapshot.py`

## 核心特性与已验证参数

1. **循线与视觉前瞻控速**
   - 直道基准：`750‰`，视觉急弯前瞻：`600‰`，过弯降速步长：`2%/格`
   - 抑摆 PD：`LINE_CONTROL_KP = 340`、`LINE_CONTROL_KD = 280`
   - 极限弯内轮下限：`+60‰`（平滑不卡死），2 帧短暂闪白防抖，永不因丢线 `FAULT_LINE` 弃权
2. **TIM1/TIM4 编码器闭环连续平滑正弦绕障**
   - 左轮编码器：`TIM1_CH1/CH2`（`PA8 / PA9`，AF1，正向 `+1780 脉冲/圈`）
   - 右轮编码器：`TIM4_CH1/CH2`（`PB6 / PB7`，AF2，软件取反正向 `+1765 脉冲/圈`）
   - 触发条件：障碍侵入安全走廊、距离 `<= 36 cm`、占宽 `>= 25%`、连续 3 帧、且 `|pos| <= 5` 或距离 `<= 22 cm`
   - 选边逻辑：MaixCAM2 以同高度黑线点（遮挡时沿用上一帧 `last_line_x`）为参照基准计算 `obs_offset`，障碍在黑线右侧必左绕、在左侧必右绕
   - 绕障动作：`180 ms` 硬急刹 → 连续正弦弧线（`max_diff = 775`、`total_ticks = 5600`、`base_pwm = 580`）→ `p >= 40%` 起高灵敏抓线（`1–6` 路黑）→ `p >= 50%` 降速 `450‰` + 视觉提前对准 → `p >= 75%` 持续画弧直到检测到黑线 → 回线后 `450 ms` `300‰` 慢速咬线
3. **终点锁刹（适配弯道斜入终点）**
   - `FINISH_T(VISION+SENSOR)`：视觉报终点 T 后 `800 ms` 内禁止触发绕障，且车底 `>= 5` 路黑随时立即锁刹
   - `FINISH_T(SENSOR)`：无视觉兜底 `>= 6` 路黑连续 2 帧（`50 ms`）锁刹（避障后冷却 `300 ms`）

## 恢复烧录命令（macOS）

```bash
cp firmware/line_follow_v2_0/build/nucleo_line_follow_v1.bin /tmp/line_follow_v2_0.bin
"/Users/ch/Library/Application Support/stm32cube/bundles/programmer/2.24.0+st.1/bin/STM32_Programmer_CLI" \
  -c port=SWD mode=UR freq=100 -w /tmp/line_follow_v2_0.bin 0x08000000 -v -rst
```

# 循迹避障固件归档：v3.0（中速稳定满分版：全视野避障 + 编码器正弦弧 + 18s 终点减速锁刹）

- **归档日期**：2026-12-11
- **NUCLEO 固件产物**：`build/nucleo_line_follow_v1.bin`（`11188 B`，SHA-256：`a769d01897a47a6a6eca7f887f74624077be0c4736fcfbf8e7636d3fc5be2814`）
- **配套 MaixCAM2 视觉快照**：`maix_vision_uart4_v2_snapshot.py`

## 相对 v2.0 的核心升级

1. **18 秒终点门控与减速进线**
   - 起跑前 `18 秒` 完全屏蔽终点 T 检测，杜绝弯道中途误停；
   - 起跑满 `18 秒` 后自动进入终点冲线区：巡航基准降至 `400‰`、自动关闭避障（防终点旁徽章/反光误触）、开启终点检测（视觉+车底 `>= 5` 路黑，或纯车底 `>= 5` 路黑连续 2 帧锁刹）。
2. **全视野立体障碍避障**
   - MaixCAM2 移除绿色安全走廊重叠限制，对全视野 `obs_roi` 内所有满足尺寸门限（`w>=32, h>=42, pixels>=900, area>=1000`）的立体彩色障碍物均触发避障；
   - 保持黑线参照选边（遮挡时沿用 `last_line_x`）与编码器闭环正弦绕弧（`max_diff = 775`、`total_ticks = 5600`、`brake_ms = 180 ms`、`300‰` 慢速咬线）。

## 恢复烧录命令（macOS）

```bash
cp firmware/line_follow_v3_0/build/nucleo_line_follow_v1.bin /tmp/line_follow_v3_0.bin
"/Users/ch/Library/Application Support/stm32cube/bundles/programmer/2.24.0+st.1/bin/STM32_Programmer_CLI" \
  -c port=SWD mode=UR freq=100 -w /tmp/line_follow_v3_0.bin 0x08000000 -v -rst
```

# v3.6.4 弯道偏侧目标复核

从 v3.6.3 派生，沿用相机 v3.5。默认 90，80 可用于只比较起绕策略。已编译，未烧录。旧 tools/flash_arc.py 仍构建 v3.6.3。

关闭驱动后从根目录分别执行，监控确认 READY、3.6.4-a90、视觉正常和零输出。

```sh
python3 versions/v3.6.4/flash_arc.py 90
python3 tools/monitor_line_follow.py --nominal-base 850 --verbose --scenario obstacles
```

20:19 日志显示同 ID 11 在弯道失去路径参照。原版用 lost_id 同时表示编号丢失和未确认。本版区分 unconfirmed。制动前已确认，停稳后下视在线，同 ID、同侧、偏移绝对值至少 85，宽度 12–40%，估距 15–27 cm、与锁定值差不超过 8 cm、相对首票波动不超过 2 cm，四个不同新帧符合后 edge_check 转 edge_turn。阈值为试验值。串口仅传不确定标志，无法唯一识别 path_unknown。偏移参照可能变化，不能证明另一侧净空。保留故障和终点保护。

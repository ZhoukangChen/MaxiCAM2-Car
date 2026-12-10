# MaixCAM2 → NUCLEO UART4 接收诊断

这是独立的只接收诊断固件，不覆盖循线程序，也不会设置电机控制 GPIO 或发送电机命令。

## 引脚与行为

- MaixCAM2 侧 Pin 5 / 红线 / UART4_TX → NUCLEO `CN7-2 / PC11 / UART4_RX`。
- MaixCAM2 侧 Pin 6 / 黑线 / UART4_RX ← NUCLEO `CN7-1 / PC10 / UART4_TX`。本固件把 NUCLEO PC10 保持为输入，不驱动该线，先只验证相机到 NUCLEO 的方向。
- MaixCAM2 Pin 1 / 绿线 / GND 必须与 NUCLEO `CN7-8 / GND` 共地。
- UART 配置为 115200、8N1、3.3V 逻辑。NUCLEO 使用 USART2/ST-LINK 虚拟串口输出接收统计和最近字节的十六进制值。
- 收到数据时 LD2 点亮，300ms 无新字节后熄灭。没有接收数据只说明此时没有字节到达，不单独证明接线断路；相机端需要主动发送已知测试数据。

## 安全与使用

- MaixCAM2 由用户确认的侧口 5V 供电；Type-C 当前保持断开，避免两路 5V 并接。电源输出约 5.03V 是用户报告的稳压板输出端读数，本固件不测量电压。
- 烧录会复位 NUCLEO。循线固件资料记录 PB4 在复位期间有 JTAG 复用风险；烧录前关闭 AT8236 电机动力开关，车轮保持架空，不按 B1。
- 构建：`./build.sh`。产物位于 `build/`；构建不会烧录。
- 烧录命令与实际接收测试需待用户确认驱动板已断电后再执行。相机端可运行 `maixcam2_uart4_send_test.py` 每半秒发送一次短 ASCII 标记；在 NUCLEO USART2 日志检查 `total` 增长和 `last` 十六进制字节是否匹配。
- MaixCAM2 系统的 Maix Comm Protocol 可能也使用 UART4；若相机脚本打开 `/dev/ttyS4` 报忙或初始化失败，不要停止系统服务或改 pinmap，先记录完整报错再排查资源冲突。

## 适用边界

该固件只验证 MaixCAM2 → NUCLEO 的单向字节接收。尚不验证 NUCLEO → MaixCAM2、协议解析、视觉帧字段或电机控制。

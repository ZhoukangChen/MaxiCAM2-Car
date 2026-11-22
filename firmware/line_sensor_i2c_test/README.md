# YB-MUX04-2.0 复接后 I²C 检测固件

这个临时程序用于重新接线后确认 NUCLEO 能否通过 I²C 读取循线模块。此前已经完成的黑白校准和逐探头黑纸扫描仍然有效；本次只复查 I²C 通信和当前八路状态，不重新做校准。

## 接口与读数

- 循线板 5V/GND 仍由 NUCLEO 的 5V/GND 提供。
- `SCL → D15/PB8/I2C1_SCL`，`SDA → D14/PB9/I2C1_SDA`。
- 模块 I²C 地址为 `0x12`；八路数字状态寄存器为 `0x30`。返回字节 bit7 到 bit0 依次对应 X1 到 X8。
- NUCLEO 将结果通过 ST-LINK 虚拟串口 USART2 输出，115200 baud、8N1。输出示例：`I2C_OK addr=0x12 reg=0x30 raw=0xFF bits=11111111 X1=1 ... X8=1`。

串口每约 300 ms 输出一次。稳定返回 `I2C_OK` 代表地址与寄存器读通；白底此前记录为 `0xFF`。如需确认复接后的八个探头都响应，再把黑色纸条短暂依次移过 X1–X8，观察对应位变化；无需重新校准。

## 安全与使用

此固件不驱动电机、不读取 MaixCAM2，也不启用自动循迹。它启动后将 AT8236 的四个控制脚保持低电平。烧录前仍先关闭稳压板和 AT8236 的动力开关，避免 NUCLEO 复位时电机意外动作；NUCLEO Mini-USB 保持连接，循线板继续从 NUCLEO 取 5V。

在本目录运行 `./build.sh`，构建产物放在并忽略于 `build/`。之后从 STM32CubeProgrammer 使用 Connect Under Reset 烧录，并在 Mac 串口终端打开 ST-LINK 虚拟串口。

- `I2C_OK ...`：收到地址 `0x12` 的应答并读到 `0x30`。
- `I2C_ERR stage=ADDR_W code=NACK`：模块没有应答地址；先检查 5V、GND、SCL、SDA 的复接位置。
- `TIMEOUT`、`BUS_BUSY` 或 `BUS_ERROR`：程序记录超时阶段和 I²C 状态寄存器，用于区分总线未空闲、时序超时和外设报错。

这只是复接检查程序，不是循迹固件。检查完成后还要恢复正式视觉/循迹程序；当前固件不会读取相机 UART。

## 依据

- Yahboom 模块资料：I²C 地址 `0x12`、读取寄存器 `0x30`、X1–X8 位序及单字节读取方法：<https://www.yahboom.net/study/8-LP/12732/>
- STM32F446 参考手册 RM0390：I²C 单字节接收时先清 ACK、再清 ADDR 并发出 STOP：<https://www.st.com/resource/en/reference_manual/dm00135183-stm32f446xx-advanced-arm-based-32bit-mcus-stmicroelectronics.pdf>

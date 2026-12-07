# 左右轮慢衰减（驱动↔刹车）10 kHz PWM 死区对照测试

这是独立对照固件，不覆盖原有快衰减死区测试固件 `motor_deadzone_test/` 或循线固件 `line_follow_v1/`。

## 原理与引脚映射（无需改动任何接线）

- 原有 `motor_deadzone_test` 采用快衰减（驱动 `1,0` ↔ 滑行 `0,0`），低占空比下电流断续，实测空转起转死区约 500‰。
- 本固件改为 **慢衰减（驱动 `1,0` ↔ 刹车 `1,1`）**，频率保持 **10 kHz**（TIM2，16 MHz HSI，`PSC=0`、`ARR=1599`）：
  - **右轮 MOTOR-A**：`AIN2/PB5` 拉高，`AIN1/PB3`（`TIM2_CH2` / AF1）输出反相 PWM（低电平驱动、高电平刹车续流）。
  - **左轮 MOTOR-B**：`BIN1/PB4` 拉高，`BIN2/PB10`（`TIM2_CH3` / AF1）输出反相 PWM（低电平驱动、高电平刹车续流）。
- 待机、超时、错误或 1000 ms 脉冲结束后，立即关闭 TIM2 输出并将四路控制脚全部切回 GPIO 低电平（`0,0`），使 AT8236 进入低功耗休眠。

## 使用方式（macOS，项目根目录）

- 左轮测试（例如 300‰）：
  `/tmp/nucleo-vcp-read-20261207-1536/bin/python tools/run_motor_left_slow_decay_test.py 300`
- 右轮测试（例如 300‰）：
  `/tmp/nucleo-vcp-read-20261207-1536/bin/python tools/run_motor_right_slow_decay_test.py 300`

烧录前务必关闭 AT8236 动力电源；测试时架空车轮，手放在电源开关旁，脚本核对固件后按回车触发一次 1000 ms 脉冲。

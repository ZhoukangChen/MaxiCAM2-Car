# 左右轮 PWM 起转死区测试

该测试固件通过 NUCLEO 的 ST-LINK 虚拟串口接收单轮测试命令。每次只驱动一个轮子，使用指定千分比 PWM，持续 1 秒后自动归零。左轮 MOTOR-B 使用 BIN1/PB4（TIM3_CH1）；右轮 MOTOR-A 使用 AIN2/PB5（TIM3_CH2）。方向映射沿用此前已实测的前进方向。

## 安全行为

- 上电和复位时四个 AT8236 输入先拉低，PWM 为零。
- 主机必须先读到唯一就绪标识，再按回车；脚本发送 `ARM`，收到 ARM 确认后才发送单轮 PWM。
- `PWM` 仅接受 1–1000‰；固件只运行 1000 ms，随后将两路 PWM 清零并把方向输入拉低。
- 固件不会自行启动电机；串口数据错误、超限、超时均保持输出低。

## macOS 脚本

在项目根目录运行以下命令之一。参数是 PWM 千分比，例如 `750` 表示 75% 占空比；脚本确认固件后按回车只测试一次，Ctrl+C 可取消。

```sh
/tmp/nucleo-vcp-read-20261207-1536/bin/python tools/run_motor_left_deadzone_test.py 750
/tmp/nucleo-vcp-read-20261207-1536/bin/python tools/run_motor_right_deadzone_test.py 750
```

测试前将车架稳定垫起、让两个驱动轮离地，并打开 AT8236 电机电源。手放在 AT8236 电源开关旁；一次只执行一侧。不同 PWM 值之间先等电机完全停下，再进行下一次测试。该测试记录用户观察到的起转/未起转点，不测实际 RPM，也不自动推算最终死区。

## 构建与烧录

```sh
sh firmware/motor_deadzone_test/build.sh
```

构建不会烧录。烧录会替换 NUCLEO 当前固件；烧录前关闭 AT8236 电机电源，保留 NUCLEO Mini-USB。该固件不读取循线传感器或 MaixCAM2 视觉数据。

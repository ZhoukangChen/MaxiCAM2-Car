# AT8236 逐路满占空比 PWM 对照

此独立固件用来和 50% PWM 及 GPIO 直通测试对比。它沿用相同的 TIM3 和 AF2 引脚路径，但把比较值设为 1000‰，对右轮 A、左轮 B 分别输出 200ms。STM32F446 的 PWM1 在 CCR 大于 ARR 时会保持输出高电平，所以该测试能检查 TIM3/AF2 路径能否达到近似直通高电平效果；具体行为见 [ST RM0390 的 PWM 模式说明](https://www.st.com/resource/en/reference_manual/dm00135183.pdf#page=532)。

接线仍是 MOTOR-A 右轮 D4/PB5（TIM3_CH2），MOTOR-B 左轮 D5/PB4（TIM3_CH1）。NUCLEO 启动后四路输入保持低；串口收到 `ARM` 后的 5 秒内收到 `A` 或 `B` 才会触发对应一路 200ms，随后 PWM 归零、方向输入拉低。

## 安全步骤

1. 烧录前关闭 AT8236 的 VM 和稳压板动力输出；NUCLEO 保持 Mini-USB 供电。当前 PB4/D5 接电机输入，烧录会复位主控。
2. 点动前将车架稳定架起，确认两个驱动轮离地，并开启 AT8236 VM。
3. 运行 `tools/run-motor-pwm-full-duty-test.ps1`。输入 `RUN` 后，脚本先用 `ARM` 回复核对独有的 1000‰ 标识，再依次测试 A、B。

## 如何判断

- 1000‰ PWM 能转、500‰ PWM 不转、GPIO 直通能转：TIM3/AF2 路径可工作，50% PWM 在当前电机/供电条件下可能低于起转门槛。
- GPIO 直通能转，但 1000‰ PWM 不转：重点查 TIM3 通道、AF2 引脚配置和 MCU 引脚实际波形。
- 1000‰ PWM 与 GPIO 直通都不转：重点查 VM 带载能力、驱动板输出、电机接头和公共接地。

串口确认的是固件执行了命令，不能替代观察车轮，也不测量电机端电压或电流。

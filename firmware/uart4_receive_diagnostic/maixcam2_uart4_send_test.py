from maix import uart
import time


# 中文注释：每半秒发一条短标记，供 NUCLEO UART4_RX 诊断固件验证接收方向。
serial = uart.UART("/dev/ttyS4", 115200)

for sequence in range(10):
    message = f"UART4_TEST,{sequence:02d}\r\n".encode("ascii")
    serial.write(message)
    print("UART4 已发送：", message)
    time.sleep(0.5)

print("UART4 测试发送结束。")

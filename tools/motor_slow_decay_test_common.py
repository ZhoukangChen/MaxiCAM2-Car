#!/usr/bin/env python3
"""左右轮单次慢衰减（驱动<->刹车）10kHz PWM 死区对照测试的公共逻辑。"""

import argparse
from datetime import datetime
import re
import sys
import tempfile
from pathlib import Path


READY = (
    "MOTOR_SLOW_DECAY_TEST_READY; 10kHz slow_decay; outputs low; pwm=1..1000; duration=1000ms"
)
ARMED = "ARMED 5s; slow_decay 10kHz; send LEFT or RIGHT and PWM"
PULSE_MS = 1000


def read_until(port, pattern: str, timeout_seconds: float, log_file):
    """中文注释：等待指定固件回报并记录原始串口行，超时就不发后续动作。"""
    import time

    deadline = time.monotonic() + timeout_seconds
    while time.monotonic() < deadline:
        line = port.readline().decode("utf-8", errors="replace").strip()
        if not line:
            continue
        stamp = datetime.now().astimezone().isoformat(timespec="milliseconds")
        record = f"[{stamp}] RX {line}"
        print(record, flush=True)
        log_file.write(record + "\n")
        log_file.flush()
        if re.search(pattern, line):
            return line
    return None


def main(motor: str) -> int:
    parser = argparse.ArgumentParser(
        description=f"使用慢衰减（驱动<->刹车）10kHz PWM 单独测试{motor}轮，持续 {PULSE_MS} ms 后自动停止。"
    )
    parser.add_argument("pwm", type=int, help="PWM 千分比，范围 1–1000；例如 750 表示千分之七百五十")
    parser.add_argument("--port", default="/dev/cu.usbmodem11303",
                        help="NUCLEO 的 macOS ST-LINK 虚拟串口")
    parser.add_argument("--baud", type=int, default=115200)
    args = parser.parse_args()

    if not 1 <= args.pwm <= 1000:
        parser.error("PWM 必须为 1 到 1000‰")

    try:
        import serial
    except ImportError:
        print("缺少 pyserial。请用项目已有虚拟环境运行此脚本。", file=sys.stderr)
        return 2

    log_path = Path(tempfile.gettempdir()) / (
        f"motor-{motor.lower()}-slow-decay-{datetime.now().strftime('%Y%m%d-%H%M%S')}.log"
    )
    port = serial.Serial(port=None, baudrate=args.baud, timeout=0.25)
    # 中文注释：先关闭 DTR/RTS，再打开虚拟串口，避免复位 NUCLEO。
    port.dtr = False
    port.rts = False
    port.port = args.port

    try:
        port.open()
        port.reset_input_buffer()
        with log_path.open("w", encoding="utf-8") as log_file:
            print(f"运行记录写入：{log_path}")
            ready = read_until(port, re.escape(READY), 4.0, log_file)
            if ready is None:
                print("未检测到慢衰减死区测试固件；没有发送电机命令。", file=sys.stderr)
                return 1

            print(f"将使用【慢衰减 10kHz】测试 {motor} 轮，PWM={args.pwm}‰，运行 {PULSE_MS} ms。")
            print("请先架空车轮、打开 AT8236，并把手放在电源开关旁。")
            try:
                answer = input("按回车执行一次；Ctrl+C 取消：")
            except KeyboardInterrupt:
                print("已取消；没有发送电机启动命令。")
                return 0
            if answer:
                print("已取消；没有发送电机启动命令。")
                return 0

            port.write(b"ARM\n")
            port.flush()
            if read_until(port, re.escape(ARMED), 2.0, log_file) is None:
                print("没有收到 ARM 确认；未发送单轮 PWM 命令。", file=sys.stderr)
                return 1

            command = f"{motor} {args.pwm}\n".encode("ascii")
            port.write(command)
            port.flush()
            start_pattern = re.escape(
                f"SLOW_DECAY_START motor={motor} pwm={args.pwm}permille duration={PULSE_MS}ms"
            )
            done_pattern = re.escape(
                f"SLOW_DECAY_DONE motor={motor} outputs=low"
            )
            started = read_until(port, start_pattern, 2.0, log_file)
            done = read_until(port, done_pattern, 3.0, log_file)
            if started is None or done is None:
                print("未收到完整停止确认；如果轮子还在动，立即关闭 AT8236。",
                      file=sys.stderr)
                return 1
            print("单轮慢衰减脉冲完成，固件已将四路输出拉低。请记录该 PWM 下轮子是否起转。")
            return 0
    except serial.SerialException as exc:
        print(f"串口错误：{exc}", file=sys.stderr)
        return 1
    finally:
        if port.is_open:
            port.close()


if __name__ == "__main__":
    raise SystemExit("请通过左右轮专用脚本调用公共逻辑。")

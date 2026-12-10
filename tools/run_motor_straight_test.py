#!/usr/bin/env python3
"""通过 ST-LINK 虚拟串口，触发一次 3 秒双轮等 PWM 直行测试。"""

import argparse
from datetime import datetime
import re
import sys
import tempfile
from pathlib import Path


READY = "MOTOR_STRAIGHT_TEST_READY; duration=3000ms; outputs low; ARM then S"
ARMED = "ARMED 5s; send S; equal PWM=750permille duration=3000ms"


def read_until(port, pattern: str, deadline_seconds: float, log_file):
    import time

    deadline = time.monotonic() + deadline_seconds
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


def main() -> int:
    parser = argparse.ArgumentParser(
        description="只触发一轮 750‰ 等 PWM、3 秒直行；不是转速测量。"
    )
    parser.add_argument("--port", default="/dev/cu.usbmodem11303",
                        help="NUCLEO 的 macOS ST-LINK 虚拟串口")
    parser.add_argument("--baud", type=int, default=115200)
    args = parser.parse_args()

    try:
        import serial
    except ImportError:
        print("缺少 pyserial。请使用项目已有环境运行此脚本。", file=sys.stderr)
        return 2

    log_path = Path(tempfile.gettempdir()) / (
        f"motor-straight-test-{datetime.now().strftime('%Y%m%d-%H%M%S')}.log"
    )
    port = serial.Serial(port=None, baudrate=args.baud, timeout=0.25)
    # 中文注释：先关闭 DTR/RTS 再打开串口，避免 ST-LINK 虚拟串口复位 NUCLEO。
    port.dtr = False
    port.rts = False
    port.port = args.port

    try:
        port.open()
        port.reset_input_buffer()
        with log_path.open("w", encoding="utf-8") as log_file:
            print(f"运行记录写入：{log_path}")
            ready = read_until(port, re.escape(READY), 3.0, log_file)
            if ready is None:
                print("未检测到直行测试固件；没有发送 ARM/S，请检查当前 NUCLEO 固件。",
                      file=sys.stderr)
                return 1

            print("直行测试固件已确认。接下来两轮将以 750‰ 前进 3 秒。")
            print("请确认车辆位于水平、畅通的直道，并把手放在 AT8236 电源开关旁。")
            try:
                answer = input("按回车开始；按 Ctrl+C 取消：")
            except KeyboardInterrupt:
                print("已取消；没有发送电机启动命令。")
                return 0
            if answer:
                print("已取消；没有发送电机启动命令。")
                return 0

            port.write(b"ARM\n")
            port.flush()
            print("TX ARM", flush=True)
            armed = read_until(port, re.escape(ARMED), 2.0, log_file)
            if armed is None:
                print("未收到正确的等 PWM ARM 确认；未发送 S。", file=sys.stderr)
                return 1

            port.write(b"S\n")
            port.flush()
            print("TX S", flush=True)
            start = read_until(port, r"^STRAIGHT_START;", 2.0, log_file)
            # 中文注释：脉冲本身持续3秒，留出调度和串口缓冲余量等待归零回报。
            done = read_until(port, r"^STRAIGHT_DONE; PWM=0", 5.0, log_file)
            if start is None or done is None:
                print("没有收到完整的启动/归零确认；如车仍在动，请立即关闭 AT8236。",
                      file=sys.stderr)
                return 1

            print("脉冲完成，固件已将 PWM 归零。请记录车身是否向左或向右偏。")
            return 0
    except serial.SerialException as exc:
        print(f"串口错误：{exc}", file=sys.stderr)
        return 1
    finally:
        if port.is_open:
            port.close()


if __name__ == "__main__":
    raise SystemExit(main())

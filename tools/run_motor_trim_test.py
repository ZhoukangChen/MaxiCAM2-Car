#!/usr/bin/env python3
"""设置右轮正 PWM 补偿，并触发一次 3 秒直行试验。"""

import argparse
from datetime import datetime
import re
import sys
import tempfile
from pathlib import Path


BASE_DUTY_PERMILLE = 750
MAX_COMPENSATION_PERCENT = 33
READY = (
    "MOTOR_TRIM_TEST_READY; base=750permille; duration=3000ms; "
    "compensation=0..33%; outputs low"
)


def expected_right_duty(compensation_percent: int) -> int:
    """中文注释：补偿百分比相对右轮 750‰ 基础 PWM 计算，四舍五入到整数‰。"""
    return (BASE_DUTY_PERMILLE * (100 + compensation_percent) + 50) // 100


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


def read_compensation(prompt: str) -> int | None:
    try:
        value = int(input(prompt).strip())
    except (ValueError, EOFError):
        print("请输入 0 到 33 之间的整数百分比。", file=sys.stderr)
        return None
    except KeyboardInterrupt:
        print("已取消；没有发送电机启动命令。")
        return None

    if not 0 <= value <= MAX_COMPENSATION_PERCENT:
        print("补偿范围为 0–33%；超出范围不会启动电机。", file=sys.stderr)
        return None
    return value


def main() -> int:
    parser = argparse.ArgumentParser(
        description="右轮按相对百分比增加 PWM，进行一次 3 秒直行测试。"
    )
    parser.add_argument("--port", default="/dev/cu.usbmodem11303",
                        help="NUCLEO 的 macOS ST-LINK 虚拟串口")
    parser.add_argument("--baud", type=int, default=115200)
    parser.add_argument("--right-compensation", type=int,
                        help="右轮相对 PWM 补偿百分比，范围 0–33")
    args = parser.parse_args()

    if args.right_compensation is not None and not (
        0 <= args.right_compensation <= MAX_COMPENSATION_PERCENT
    ):
        parser.error("--right-compensation 必须在 0 到 33 之间")

    try:
        import serial
    except ImportError:
        print("缺少 pyserial。请使用项目已有环境运行此脚本。", file=sys.stderr)
        return 2

    log_path = Path(tempfile.gettempdir()) / (
        f"motor-trim-test-{datetime.now().strftime('%Y%m%d-%H%M%S')}.log"
    )
    port = serial.Serial(port=None, baudrate=args.baud, timeout=0.25)
    # 中文注释：关闭 DTR/RTS 后再打开串口，避免 ST-LINK 虚拟串口复位 NUCLEO。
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
                print("未检测到右轮补偿测试固件；没有发送电机命令。",
                      file=sys.stderr)
                return 1

            compensation = args.right_compensation
            if compensation is None:
                compensation = read_compensation(
                    "输入右轮相对补偿百分比（0–33，例如 5 表示 +5%）："
                )
                if compensation is None:
                    return 0

            right_duty = expected_right_duty(compensation)
            expected_config = (
                f"COMP_OK percent={compensation} L=750permille "
                f"R={right_duty} duration=3000ms"
            )
            port.write(f"C{compensation}\n".encode("ascii"))
            port.flush()
            configured = read_until(port, re.escape(expected_config), 2.0, log_file)
            if configured is None:
                print("固件未确认补偿值；没有发送电机启动命令。", file=sys.stderr)
                return 1

            print(
                f"已确认：左轮 MOTOR-B={BASE_DUTY_PERMILLE}‰，"
                f"右轮 MOTOR-A={right_duty}‰（相对补偿 +{compensation}%），前进 3 秒。"
            )
            print("请确认车辆在水平、畅通的直道，并把手放在 AT8236 电源开关旁。")
            try:
                answer = input("按回车开始；按 Ctrl+C 取消：")
            except KeyboardInterrupt:
                print("已取消；没有发送电机启动命令。")
                return 0
            if answer:
                print("已取消；没有发送电机启动命令。")
                return 0

            expected_armed = (
                f"ARMED 5s; send S; L=750permille R={right_duty} duration=3000ms"
            )
            port.write(b"ARM\n")
            port.flush()
            print("已确认启动条件", flush=True)
            armed = read_until(port, re.escape(expected_armed), 2.0, log_file)
            if armed is None:
                print("固件未确认电机 PWM；未发送启动脉冲。", file=sys.stderr)
                return 1

            port.write(b"S\n")
            port.flush()
            print("开始 3 秒直行测试", flush=True)
            expected_start = (
                f"^STRAIGHT_START; L=750permille R={right_duty}permille "
                "duration=3000ms$"
            )
            start = read_until(port, expected_start, 2.0, log_file)
            # 中文注释：脉冲本身为3秒，留出调度及串口缓冲余量等待归零回报。
            done = read_until(port, r"^STRAIGHT_DONE; PWM=0 inputs low$", 5.0, log_file)
            if start is None or done is None:
                print("未收到完整的启动/归零回报；如车仍在动，请立即关闭 AT8236。",
                      file=sys.stderr)
                return 1

            print("测试结束，固件已将 PWM 归零。记录车辆是否仍右偏、走直或左偏。")
            return 0
    except serial.SerialException as exc:
        print(f"串口错误：{exc}", file=sys.stderr)
        return 1
    finally:
        if port.is_open:
            port.close()


if __name__ == "__main__":
    raise SystemExit(main())

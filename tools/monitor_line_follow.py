#!/usr/bin/env python3
"""在 macOS 上只读监控 NUCLEO 八路循线串口遥测。"""

import argparse
from datetime import datetime
import re
import sys
import tempfile
from pathlib import Path


FRAME_RE = re.compile(
    r"state=(?P<state>\S+)\s+"
    r"raw=0x(?P<raw>[0-9A-Fa-f]{1,2})\s+"
    r"black=0x(?P<black>[0-9A-Fa-f]{1,2})\s+"
    r"l2fix=(?P<l2fix>\d+)\s+"
    r"count=(?P<count>\d+)\s+"
    r"(?:rawCount=(?P<rawCount>\d+)\s+)?"
    r"b1=(?P<b1>\d+)\s+"
    r"pos=(?P<pos>-?\d+)\s+"
    r"pwmL=(?P<pwmL>\d+)\s+"
    r"pwmR=(?P<pwmR>\d+)"
    r"(?:\s+rpmL=(?P<rpmL>-?\d+)\s+rpmR=(?P<rpmR>-?\d+))?"
)


def pattern_for_mask(value: int) -> str:
    """中文注释：模块位序为 bit7=X1（车体左）到 bit0=X8（车体右）。"""
    return " ".join(
        f"X{index + 1}:{'黑' if value & (1 << (7 - index)) else '白'}"
        for index in range(8)
    )


def line_side(position: int, black_count: int, t_min_black: int,
              center_deadband: int) -> str:
    """中文注释：pos 是传感器加权单位，不是毫米；T/宽黑带时中心不唯一。"""
    if black_count == 0:
        return "未检测到黑线"
    if black_count >= t_min_black:
        return "T/宽黑带（中心不唯一）"
    if position > center_deadband:
        return "黑线在车头中线右侧"
    if position < -center_deadband:
        return "黑线在车头中线左侧"
    return "黑线接近车头中线"


def steering_decision(state: str, left_pwm: int, right_pwm: int,
                      right_compensation_tenths_percent: int) -> tuple[str, int]:
    """中文注释：先抵消右轮增益，再估算差速转向；不代表实际 RPM。"""
    if left_pwm == 0 and right_pwm == 0:
        return "停止/待机", 0

    # 中文注释：右轮输出已乘以 (1000 + tenths_percent) / 1000，需还原后比较。
    right_gain = 1000 + right_compensation_tenths_percent
    right_equivalent = (right_pwm * 1000 + right_gain // 2) // right_gain
    if left_pwm > right_equivalent:
        return "估算右转（左轮等效 PWM 较高）", right_equivalent
    if left_pwm < right_equivalent:
        return "估算左转（右轮等效 PWM 较高）", right_equivalent
    if state in {"START_SEEK_T", "START_CLEAR_T", "FOLLOW"}:
        return "估算直行", right_equivalent
    return "左右等效 PWM", right_equivalent


def parse_frame(line: str, t_min_black: int, center_deadband: int,
                right_compensation_tenths_percent: int):
    match = FRAME_RE.search(line)
    if not match:
        return None

    values = match.groupdict()
    raw = int(values["raw"], 16)
    black = int(values["black"], 16)
    raw_black_count = int(values.get("rawCount") or (8 - raw.bit_count()))
    count = int(values["count"])
    position = int(values["pos"])
    left_pwm = int(values["pwmL"])
    right_pwm = int(values["pwmR"])
    rpm_left = values.get("rpmL")
    rpm_right = values.get("rpmR")

    # 中文注释：raw 中 0 表示黑、1 表示白；black 是补偿后的黑态掩码。
    raw_pattern = pattern_for_mask(~raw & 0xFF)
    black_pattern = pattern_for_mask(black)
    position_text = line_side(position, count, t_min_black, center_deadband)
    decision, right_equivalent = steering_decision(
        values["state"], left_pwm, right_pwm, right_compensation_tenths_percent
    )
    if rpm_left is None or rpm_right is None:
        speed_text = "实测轮速=不可用（固件无编码器读数）"
    else:
        speed_text = f"实测RPM L={rpm_left} R={rpm_right}"

    timestamp = datetime.now().astimezone().isoformat(timespec="milliseconds")
    return (
        f"[{timestamp}] {values['state']} | 原始探头: {raw_pattern} | "
        f"补偿后黑态: {black_pattern} (l2fix={values['l2fix']}) | "
        f"raw=0x{raw:02X} raw黑数={raw_black_count}/8 "
        f"终点T候选={'是' if raw_black_count == 8 else '否'} "
        f"black=0x{black:02X} count={count} | "
        f"线位置: {position_text}, pos={position:+d} | "
        f"决策: {decision} | PWM命令 L={left_pwm}‰ R={right_pwm}‰ "
        f"(右轮等效≈{right_equivalent}‰) | {speed_text}"
    )


def main() -> int:
    parser = argparse.ArgumentParser(
        description="持续读取循线状态、八路探头、线位置和左右 PWM 命令；不会发送串口数据。"
    )
    parser.add_argument("--port", default="/dev/cu.usbmodem11303",
                        help="NUCLEO 的 macOS 串口设备名")
    parser.add_argument("--baud", type=int, default=115200,
                        help="串口波特率，默认 115200")
    parser.add_argument("--t-min-black", type=int, default=6,
                        help="固件判作 T/宽黑带的黑态通道数，默认 6")
    parser.add_argument("--center-deadband", type=int, default=1,
                        help="把 pos 多大范围显示为接近中线，默认 1")
    parser.add_argument("--right-compensation-tenths-percent", type=int, default=29,
                        help="右轮比例补偿的 0.1%% 单位；29 表示 2.9%%，默认取当前循线固件配置")
    args = parser.parse_args()

    if args.right_compensation_tenths_percent < 0:
        parser.error("--right-compensation-tenths-percent 不能为负数")

    try:
        import serial
    except ImportError:
        print("缺少 pyserial。请用项目已有环境运行：", file=sys.stderr)
        print("/tmp/nucleo-vcp-read-20261207-1536/bin/python tools/monitor_line_follow.py",
              file=sys.stderr)
        return 2

    log_path = Path(tempfile.gettempdir()) / (
        f"line-follow-monitor-{datetime.now().strftime('%Y%m%d-%H%M%S')}.log"
    )
    port = serial.Serial(port=None, baudrate=args.baud, timeout=0.25)
    # 中文注释：先关闭 DTR/RTS 再打开端口，避免主控被串口控制线复位。
    port.dtr = False
    port.rts = False
    port.port = args.port

    try:
        port.open()
        port.reset_input_buffer()
        print(f"只读监控中：{args.port} @ {args.baud} baud；不发送命令。")
        print("RPM 无法由当前固件测出；本脚本会明确标注为不可用，不把 PWM 当转速。")
        print(f"原始串口日志：{log_path}")
        with log_path.open("w", encoding="utf-8") as log_file:
            while True:
                text = port.readline().decode("utf-8", errors="replace").strip()
                if not text:
                    continue
                record = parse_frame(text, args.t_min_black, args.center_deadband,
                                     args.right_compensation_tenths_percent)
                if record is None:
                    stamp = datetime.now().astimezone().isoformat(timespec="milliseconds")
                    record = f"[{stamp}] 事件/原始行: {text}"
                print(record, flush=True)
                log_file.write(record + "\n")
                log_file.flush()
    except KeyboardInterrupt:
        print("\n监控停止；串口内容已保存。")
    except serial.SerialException as exc:
        print(f"串口错误：{exc}", file=sys.stderr)
        return 1
    finally:
        if port.is_open:
            port.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

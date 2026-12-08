#!/usr/bin/env python3
"""NUCLEO 八路循线 + MaixCAM2 视觉前瞻实时监控与实测帧同步工具（只读串口）。

特性：
1. 完整解析 v0.4/v0.5/v0.6 遥测帧（含 conf、带符号 pwmL/pwmR、visOk/visFresh/visCurve/visBase）。
2. 优先使用 pyserial；无 pyserial 时自动降级到 macOS 标准库 termios，开箱即用。
3. 每次启动自动清空 vision_run_frames/ 中上一次的串口日志与 CSV，并记录本次完整结构化 CSV。
4. 可选 --sync-frames：退出时自动清空旧视觉帧并从 maixcam2:/tmp/last_run_frames/ 拉取本次全部帧。
"""

import argparse
from collections import Counter
import csv
from datetime import datetime
import glob
import os
from pathlib import Path
import re
import select
import subprocess
import sys
import termios

# 中文注释：兼容 v0.4/v0.5/v0.6 串口帧格式，支持带符号 PWM（急弯内轮反转）与视觉前瞻字段。
FRAME_RE = re.compile(
    r"state=(?P<state>\S+)\s+"
    r"raw=0x(?P<raw>[0-9A-Fa-f]{1,2})\s+"
    r"black=0x(?P<black>[0-9A-Fa-f]{1,2})\s+"
    r"l2fix=(?P<l2fix>\d+)\s+"
    r"count=(?P<count>\d+)\s+"
    r"(?:rawCount=(?P<rawCount>\d+)\s+)?"
    r"b1=(?P<b1>\d+)\s+"
    r"pos=(?P<pos>-?\d+)\s+"
    r"(?:conf=(?P<conf>\d+)\s+)?"
    r"pwmL=(?P<pwmL>-?\d+)\s+"
    r"pwmR=(?P<pwmR>-?\d+)"
    r"(?:\s+visOk=(?P<visOk>\d+)"
    r"(?:\s+visErr=(?P<visErr>\d+))?"
    r"(?:\s+visSeq=(?P<visSeq>\d+))?"
    r"(?:\s+visFlags=0x(?P<visFlags>[0-9A-Fa-f]{1,2}))?"
    r"(?:\s+visConf=(?P<visConf>\d+))?"
    r"(?:\s+visAge=(?P<visAge>\d+))?"
    r"\s+visFresh=(?P<visFresh>\d+)\s+visCurve=(?P<visCurve>-?\d+)(?:\s+visBase=(?P<visBase>\d+))?)?"
)


def detect_default_port() -> str:
    """中文注释：自动探测 macOS 上连接的 NUCLEO 串口，未找到时回落常见路径。"""
    candidates = sorted(glob.glob("/dev/cu.usbmodem*"))
    return candidates[0] if candidates else "/dev/cu.usbmodem1303"


def visual_bar(mask: int) -> str:
    """中文注释：将 8 路黑态掩码渲染为可视化条（bit7=X1左 .. bit0=X8右）。"""
    return "".join("█" if (mask & (1 << (7 - i))) else "░" for i in range(8))


def steering_label(state: str, left_pwm: int, right_pwm: int) -> str:
    if left_pwm == 0 and right_pwm == 0:
        return "停止"
    if left_pwm < 0 and right_pwm > 0:
        return "急左反转"
    if right_pwm < 0 and left_pwm > 0:
        return "急右反转"
    if left_pwm > right_pwm + 10:
        return "右偏纠偏"
    if right_pwm > left_pwm + 10:
        return "左偏纠偏"
    if state in {"START_SEEK_T", "START_CLEAR_T", "FOLLOW"}:
        return "直行"
    return "运行"


def vision_mode_label(vis_fresh: int | None, vis_base: int | None, nominal_base: int) -> str:
    if vis_fresh is None:
        return "无视觉字段"
    if vis_fresh == 0:
        return "离线/回落"
    if vis_base is None:
        return "影子在线"
    if vis_base > nominal_base + 15:
        return "直道提速"
    if vis_base < nominal_base - 15:
        return "急弯减速"
    return "正常领航"


def parse_frame(line: str, nominal_base: int) -> dict | None:
    match = FRAME_RE.search(line)
    if not match:
        return None

    g = match.groupdict()
    raw = int(g["raw"], 16)
    black = int(g["black"], 16)
    raw_count = int(g["rawCount"]) if g.get("rawCount") is not None else (8 - raw.bit_count())
    count = int(g["count"])
    pos = int(g["pos"])
    conf = int(g["conf"]) if g.get("conf") is not None else -1
    pwm_l = int(g["pwmL"])
    pwm_r = int(g["pwmR"])
    vis_ok = int(g["visOk"]) if g.get("visOk") is not None else None
    vis_err = int(g["visErr"]) if g.get("visErr") is not None else None
    vis_seq = int(g["visSeq"]) if g.get("visSeq") is not None else None
    vis_flags = int(g["visFlags"], 16) if g.get("visFlags") is not None else None
    vis_conf = int(g["visConf"]) if g.get("visConf") is not None else None
    vis_age = int(g["visAge"]) if g.get("visAge") is not None else None
    vis_fresh = int(g["visFresh"]) if g.get("visFresh") is not None else None
    vis_curve = int(g["visCurve"]) if g.get("visCurve") is not None else None
    vis_base = int(g["visBase"]) if g.get("visBase") is not None else None

    return {
        "timestamp": datetime.now().astimezone().isoformat(timespec="milliseconds"),
        "short_time": datetime.now().strftime("%H:%M:%S.%f")[:-3],
        "state": g["state"],
        "raw_hex": f"0x{raw:02X}",
        "black_hex": f"0x{black:02X}",
        "bar": visual_bar(black),
        "l2fix": int(g["l2fix"]),
        "count": count,
        "raw_count": raw_count,
        "b1": int(g["b1"]),
        "pos": pos,
        "conf": conf,
        "pwm_l": pwm_l,
        "pwm_r": pwm_r,
        "steer": steering_label(g["state"], pwm_l, pwm_r),
        "vis_ok": vis_ok,
        "vis_err": vis_err,
        "vis_seq": vis_seq,
        "vis_flags": f"0x{vis_flags:02X}" if vis_flags is not None else None,
        "vis_conf": vis_conf,
        "vis_age": vis_age,
        "vis_fresh": vis_fresh,
        "vis_curve": vis_curve,
        "vis_base": vis_base,
        "vis_mode": vision_mode_label(vis_fresh, vis_base, nominal_base),
    }


def format_frame_line(d: dict) -> str:
    conf_str = f"{d['conf']:3d}" if d["conf"] >= 0 else " --"
    if d["vis_fresh"] is not None:
        fresh_tag = "新鲜" if d["vis_fresh"] else "超时"
        base_str = f"{d['vis_base']}‰" if d["vis_base"] is not None else "--"
        extra = []
        if d["vis_seq"] is not None:
            extra.append(f"seq={d['vis_seq']:3d}")
        if d["vis_flags"] is not None:
            extra.append(f"flg={d['vis_flags']}")
        if d["vis_conf"] is not None:
            extra.append(f"vconf={d['vis_conf']:2d}")
        if d["vis_age"] is not None:
            extra.append(f"age={d['vis_age']}ms")
        if d["vis_err"] is not None:
            extra.append(f"err={d['vis_err']}")
        extra_str = (" | " + " ".join(extra)) if extra else ""
        vis_part = (
            f"VIS[{fresh_tag} {d['vis_mode']} | curve={d['vis_curve']:+4d} "
            f"| base={base_str} | ok={d['vis_ok']}{extra_str}]"
        )
    else:
        vis_part = "VIS[无]"

    return (
        f"[{d['short_time']}] {d['state']:<13} | [{d['bar']}] "
        f"cnt={d['count']}/{d['raw_count']} pos={d['pos']:+2d} conf={conf_str} | "
        f"PWM L={d['pwm_l']:+4d} R={d['pwm_r']:+4d} ({d['steer']:<4}) | {vis_part}"
    )


def prepare_output_dir(out_dir: Path, remote_host: str, sync_enabled: bool) -> None:
    """中文注释：每次新监控启动时清空本地上一次全部实测帧与日志，并重启 MaixCAM2 清空远端旧帧。"""
    out_dir.mkdir(parents=True, exist_ok=True)
    for old_img in out_dir.glob("frame_*.jpg"):
        old_img.unlink(missing_ok=True)
    for name in ("nucleo_raw.log", "nucleo_telemetry.csv", "vision_frames.csv"):
        (out_dir / name).unlink(missing_ok=True)
    if sync_enabled:
        print(f"已清空本地旧帧，正在重置 {remote_host} 录制目录...")
        subprocess.run(
            ["ssh", "-o", "ConnectTimeout=3", remote_host, "systemctl restart maix-vision-v2.service"],
            capture_output=True,
            text=True,
        )


def sync_maixcam2_frames(remote_host: str, remote_dir: str, out_dir: Path) -> None:
    """中文注释：清空本地旧帧并从 MaixCAM2 拉取最新一轮实测帧与 vision_frames.csv。"""
    out_dir.mkdir(parents=True, exist_ok=True)
    for old_img in out_dir.glob("frame_*.jpg"):
        old_img.unlink(missing_ok=True)
    (out_dir / "vision_frames.csv").unlink(missing_ok=True)

    print(f"\n正在从 {remote_host}:{remote_dir} 同步最新实测帧到 {out_dir} ...")
    cmd = ["scp", "-q", f"{remote_host}:{remote_dir}/*", str(out_dir)]
    result = subprocess.run(cmd, capture_output=True, text=True)
    if result.returncode == 0:
        count = len(list(out_dir.glob("frame_*.jpg")))
        print(f"同步完成：共拉取 {count} 张实测帧（已自动替换旧帧）。")
    else:
        print(f"同步未完成（可能远端尚未开启 --record-dir）：{result.stderr.strip()}", file=sys.stderr)


def iter_serial_lines(port_path: str, baud: int):
    """中文注释：优先使用 pyserial；不可用时自动使用标准库 termios 只读串口。"""
    try:
        import serial

        ser = serial.Serial(port=None, baudrate=baud, timeout=0.25)
        ser.dtr = False
        ser.rts = False
        ser.port = port_path
        ser.open()
        ser.reset_input_buffer()
        try:
            while True:
                raw = ser.readline()
                if raw:
                    yield raw.decode("utf-8", errors="replace").strip()
        finally:
            ser.close()
        return
    except ImportError:
        pass

    baud_map = {115200: termios.B115200, 57600: termios.B57600, 9600: termios.B9600}
    if baud not in baud_map:
        raise ValueError(f"termios 模式暂不支持波特率 {baud}")

    fd = os.open(port_path, os.O_RDONLY | os.O_NOCTTY | os.O_NONBLOCK)
    try:
        attrs = termios.tcgetattr(fd)
        attrs[0] = attrs[1] = attrs[3] = 0
        attrs[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
        attrs[4] = attrs[5] = baud_map[baud]
        termios.tcsetattr(fd, termios.TCSANOW, attrs)
        buf = b""
        while True:
            ready, _, _ = select.select([fd], [], [], 0.25)
            if not ready:
                continue
            chunk = os.read(fd, 4096)
            if not chunk:
                continue
            buf += chunk
            while b"\n" in buf:
                line, buf = buf.split(b"\n", 1)
                text = line.decode("utf-8", errors="replace").strip()
                if text:
                    yield text
    finally:
        os.close(fd)


def main() -> int:
    parser = argparse.ArgumentParser(
        description="只读监控 NUCLEO 循线 + 视觉前瞻遥测，并保存本次实测 CSV/日志。"
    )
    parser.add_argument("--port", default=detect_default_port(), help="NUCLEO 串口设备路径")
    parser.add_argument("--baud", type=int, default=115200, help="串口波特率，默认 115200")
    parser.add_argument(
        "--nominal-base",
        type=int,
        default=700,
        help="固件当前默认基准占空比（‰），用于判断视觉直道提速/急弯减速，默认 700",
    )
    parser.add_argument(
        "--out-dir",
        default="vision_run_frames",
        help="本次实测遥测与视觉帧保存目录，默认 vision_run_frames",
    )
    parser.add_argument(
        "--verbose",
        action="store_true",
        help="实时逐行刷屏打印每一帧（默认静默后台记录，按 Ctrl+C 后统一输出汇总）",
    )
    parser.add_argument(
        "--no-sync-frames",
        action="store_true",
        help="退出监控时跳过从 MaixCAM2 同步最新实测帧（默认自动同步并替换旧帧）",
    )
    parser.add_argument("--maix-host", default="maixcam2", help="MaixCAM2 SSH 别名，默认 maixcam2")
    parser.add_argument(
        "--maix-record-dir",
        default="/tmp/last_run_frames",
        help="MaixCAM2 端录制目录，默认 /tmp/last_run_frames",
    )
    args = parser.parse_args()

    out_dir = Path(args.out_dir)
    prepare_output_dir(out_dir, args.maix_host, not args.no_sync_frames)
    raw_log_path = out_dir / "nucleo_raw.log"
    csv_path = out_dir / "nucleo_telemetry.csv"

    state_counts = Counter()
    vis_mode_counts = Counter()
    state_transitions = []
    last_state = None
    total_frames = 0
    vis_fresh_frames = 0
    curves = []
    fresh_ages = []
    last_vis_err = None

    print(f"只读监控中：{args.port} @ {args.baud} baud（基准={args.nominal_base}‰，不发送任何串口命令）")
    print(f"结构化 CSV：{csv_path}")
    print(f"原始日志  ：{raw_log_path}")
    print("按 Ctrl+C 停止监控并输出本轮视觉辅助统计摘要。\n")

    with raw_log_path.open("w", encoding="utf-8") as raw_f, csv_path.open(
        "w", encoding="utf-8", newline=""
    ) as csv_f:
        writer = csv.writer(csv_f)
        writer.writerow(
            [
                "timestamp",
                "state",
                "raw_hex",
                "black_hex",
                "l2fix",
                "count",
                "raw_count",
                "b1",
                "pos",
                "conf",
                "pwm_l",
                "pwm_r",
                "steer",
                "vis_ok",
                "vis_err",
                "vis_seq",
                "vis_flags",
                "vis_conf",
                "vis_age",
                "vis_fresh",
                "vis_curve",
                "vis_base",
                "vis_mode",
            ]
        )
        try:
            for raw_line in iter_serial_lines(args.port, args.baud):
                parsed = parse_frame(raw_line, args.nominal_base)
                if parsed is None:
                    stamp = datetime.now().strftime("%H:%M:%S.%f")[:-3]
                    msg = f"[{stamp}] 事件/原始行: {raw_line}"
                    print(msg, flush=True)
                    raw_f.write(msg + "\n")
                    raw_f.flush()
                    continue

                total_frames += 1
                state_counts[parsed["state"]] += 1
                vis_mode_counts[parsed["vis_mode"]] += 1
                if parsed["state"] != last_state:
                    state_transitions.append((parsed["short_time"], parsed["state"]))
                    last_state = parsed["state"]
                if parsed["vis_fresh"] == 1:
                    vis_fresh_frames += 1
                    if parsed["vis_age"] is not None:
                        fresh_ages.append(parsed["vis_age"])
                if parsed["vis_curve"] is not None:
                    curves.append(parsed["vis_curve"])
                if parsed["vis_err"] is not None:
                    last_vis_err = parsed["vis_err"]

                formatted = format_frame_line(parsed)
                if args.verbose:
                    print(formatted, flush=True)
                else:
                    sys.stdout.write(
                        f"\r记录中: {total_frames:4d} 帧 | {parsed['state']:<13} | "
                        f"VIS:{parsed['vis_mode']:<4} curve={parsed['vis_curve'] if parsed['vis_curve'] is not None else 0:+4d} "
                        f"age={parsed['vis_age'] if parsed['vis_age'] is not None else 0:3d}ms   "
                    )
                    sys.stdout.flush()
                raw_f.write(formatted + "\n")
                writer.writerow(
                    [
                        parsed["timestamp"],
                        parsed["state"],
                        parsed["raw_hex"],
                        parsed["black_hex"],
                        parsed["l2fix"],
                        parsed["count"],
                        parsed["raw_count"],
                        parsed["b1"],
                        parsed["pos"],
                        parsed["conf"],
                        parsed["pwm_l"],
                        parsed["pwm_r"],
                        parsed["steer"],
                        parsed["vis_ok"],
                        parsed["vis_err"],
                        parsed["vis_seq"],
                        parsed["vis_flags"],
                        parsed["vis_conf"],
                        parsed["vis_age"],
                        parsed["vis_fresh"],
                        parsed["vis_curve"],
                        parsed["vis_base"],
                        parsed["vis_mode"],
                    ]
                )
                if total_frames % 10 == 0:
                    raw_f.flush()
                    csv_f.flush()
        except KeyboardInterrupt:
            pass

    print("\n================ 本轮监控汇总 ================")
    print(f"总解析帧数：{total_frames}")
    if total_frames > 0:
        fresh_pct = (vis_fresh_frames * 100.0) / total_frames
        print(f"状态分布  ：{dict(state_counts)}")
        print(f"视觉新鲜率：{vis_fresh_frames}/{total_frames} ({fresh_pct:.1f}%)")
        print(f"视觉控速  ：{dict(vis_mode_counts)}")
        if curves:
            print(f"曲率范围  ：min={min(curves):+d}, max={max(curves):+d}")
        if fresh_ages:
            print(f"视觉延迟  ：min={min(fresh_ages)}ms, max={max(fresh_ages)}ms")
        if last_vis_err is not None:
            print(f"CRC 坏帧数：{last_vis_err}")
        if state_transitions:
            timeline = " -> ".join(f"{t} {s}" for t, s in state_transitions)
            print(f"状态时间线：{timeline}")
    print(f"输出目录  ：{out_dir.resolve()}")

    if not args.no_sync_frames:
        sync_maixcam2_frames(args.maix_host, args.maix_record_dir, out_dir)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

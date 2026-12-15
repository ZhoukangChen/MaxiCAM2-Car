#!/usr/bin/env python3
"""NUCLEO 八路循线 + MaixCAM2 视觉前瞻实时监控与实测帧同步工具（只读串口）。

特性：
1. 完整解析 v0.4/v0.5/v0.6 遥测帧（含 conf、带符号 pwmL/pwmR、visOk/visFresh/visCurve/visBase）。
2. 优先使用 pyserial；无 pyserial 时自动降级到 macOS 标准库 termios，开箱即用。
3. 按运行编号分别保存版本清单、串口、原图、叠加图和三份 CSV。不会重启相机服务。
"""

import argparse
from collections import Counter
import csv
from datetime import datetime
import glob
import hashlib
import json
from zoneinfo import ZoneInfo
import os
from pathlib import Path
import re
import select
import subprocess
import sys
import shlex
import termios

MONITOR_VERSION = "3.5"
SHANGHAI = ZoneInfo("Asia/Shanghai")


class RunInfo:
    """只采用本次收到的设备自报版本。工具哈希指向实际执行的版本文件。"""

    def __init__(self, root, scenario, sync):
        now = datetime.now(SHANGHAI)
        # 相机 v3.2 只接受数字、下划线和 run_ 前缀。两端共享这个不可复用的编号。
        self.path = Path(root) / now.strftime("run_%Y%m%d_%H%M%S_%f")
        self.path.mkdir(parents=True, exist_ok=False)
        self.data = dict(
            run_id=self.path.name, started_at=now.isoformat(), scenario=scenario,
            monitor=MONITOR_VERSION, monitor_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
            nucleo="unknown", camera="unknown", sync="requested" if sync else "disabled",
            status="recording", warnings=[],
        )
        self.current = "unknown"
        self.save()

    def save(self):
        temp = self.path / ".versions.tmp"
        temp.write_text(json.dumps(self.data, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
        temp.replace(self.path / "versions.json")

    def observe(self, name, value):
        value = value or "unknown"
        if name == "nucleo":
            self.current = value
        previous = self.data[name]
        if previous == value or previous == "mixed":
            return
        if value == "unknown":
            return
        self.data[name] = value if previous == "unknown" else "mixed"
        if previous != "unknown":
            self.data["warnings"].append(f"{name} 版本发生变化 {previous} → {value}")
        self.save()
        print(f"\n{name} 实测版本 {self.data[name]}", flush=True)

    def finish(self, status):
        self.data.update(status=status, ended_at=datetime.now(SHANGHAI).isoformat())
        for key in ("nucleo", "camera"):
            if self.data[key] == "unknown":
                self.data["warnings"].append(f"{key} 缺少本次版本证据")
        self.save()
        print(f"监控 v{MONITOR_VERSION} | 主控 {self.data['nucleo']} | 相机 {self.data['camera']}")
        for msg in self.data["warnings"]:
            print(msg, file=sys.stderr)

# 中文注释：兼容 v0.4/v0.5/v0.6 串口帧格式，支持带符号 PWM（急弯内轮反转）与视觉前瞻字段。
FRAME_RE = re.compile(
    r"state=(?P<state>[A-Z0-9_]+)\s+"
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
        return "离线"
    if vis_base is None:
        return "影子在线"
    if vis_base > nominal_base + 15:
        return "直道提速"
    if vis_base < nominal_base - 15:
        return "降速"
    return "正常领航"


EXTRA = ("fw decision ms obsId dist width offset votes slow limit speed dl dr quiet "
         "brakeL brakeR arc away gap dup ore fe overflow invalid maxGap rxBytes pc11 pc10 mode sample totalL totalR txDrop").split()


TICK = ("ms state vis_seq flags obsId dist offset vis_age decision limit speed dl dr "
        "pwm_l pwm_r raw arc away").split()


CAPTURE_FIELDS = "fw mode sample totalL totalR pos conf vis_curve vis_conf vis_ok".split()


def parse_frame(line: str, nominal_base: int) -> dict | None:
    match = FRAME_RE.search(line)
    if not match:
        return None

    g = match.groupdict()
    # 首次打开串口可能截到半条快照。缺尾时只保留原始行。
    if " fw=" in line and not re.search(r" txDrop=\d+$", line):
        return None
    extra = dict(re.findall(r"(\w+)=(\S+)", line[match.end():]))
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
        **{key: extra.get(key, "") for key in EXTRA},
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
        "vis_mode": ("待机" if vis_fresh and g["state"] == "READY"
                     else vision_mode_label(vis_fresh, vis_base, nominal_base)),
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

    if d.get("fw"):
        distance = {"255": "无目标", "41": "远界外"}.get(d["dist"], d["dist"] + "cm")
        if not d["vis_fresh"]:
            distance = "无新数据"
        elif d["vis_flags"] and int(d["vis_flags"], 16) & 64:
            distance += "(不确定)"
        vis_part += (f" | v{d['fw']} {d['decision']} id={d['obsId']} "
                     f"d={distance} 刹车线={d['limit']}cm 估速={d['speed']}cm/s "
                     f"ΔL/R={d['dl']}/{d['dr']} gap={d['gap']} ore={d['ore']}")
    if d.get("mode") == "shadow":
        vis_part += " | 空场采集 · 障碍预判不执行"
    if d.get("fw") and not d["vis_fresh"]:
        vis_part += f" 接收字节={d['rxBytes']} PC11={d['pc11']} PC10={d['pc10']}"
    return (
        f"[{d['short_time']}] {d['state']:<13} | [{d['bar']}] "
        f"cnt={d['count']}/{d['raw_count']} pos={d['pos']:+2d} conf={conf_str} | "
        f"PWM L={d['pwm_l']:+4d} R={d['pwm_r']:+4d} ({d['steer']:<4}) | {vis_part}"
    )


def camera_marker(host, root, name, stop=False):
    # 同一编号贯穿两端。相机仅在收到请求后录制，服务保持运行。
    folder = shlex.quote(root.rstrip("/") + "/" + name)
    if stop:
        cmd = f"touch {folder}/stop"
        ack = f"{folder}/done"
    else:
        base = shlex.quote(root)
        cmd = (f"test -d {base} && test ! -e {folder} && test ! -e {base}/request && echo {name} > {base}/{name}.tmp && "
               f"mv {base}/{name}.tmp {base}/request")
        ack = f"{folder}/vision_frames.csv"
    cmd += f" || exit 1; for i in 1 2 3 4 5 6 7 8 9 10; do test -f {ack} && exit 0; sleep 0.2; done; exit 1"
    try:
        return subprocess.run(["ssh", "-o", "BatchMode=yes", "-o", "ConnectTimeout=3",
                               host, cmd], timeout=7).returncode == 0
    except (OSError, subprocess.TimeoutExpired) as exc:
        print(exc, file=sys.stderr)
        return False


def sync_maixcam2_frames(remote_host: str, remote_dir: str, info: RunInfo) -> None:
    out_dir = info.path
    info.data["sync"] = "incomplete"
    remote = f"{remote_host}:{remote_dir.rstrip('/')}/{out_dir.name}"
    if not camera_marker(remote_host, remote_dir, out_dir.name, stop=True):
        print(f"未确认录制结束，远端目录 {remote}，本地已保留串口日志。", file=sys.stderr)
        return
    dest = out_dir / "camera"
    if dest.exists():
        raise FileExistsError(f"已有相机记录，拒绝覆盖 {dest}")
    result = subprocess.run(["scp", "-o", "BatchMode=yes", "-o", "ConnectTimeout=4",
                             "-rq", remote, str(dest)])
    if result.returncode:
        print(f"未同步完整，远端目录 {remote}", file=sys.stderr)
        return
    raw = {p.stem[4:] for p in dest.glob("raw_*.jpg") if p.stat().st_size}
    marked = {p.stem[6:] for p in dest.glob("frame_*.jpg") if p.stat().st_size}
    with (dest / "vision_frames.csv").open() as stream:
        rows = set()
        for row in csv.DictReader(stream):
            info.observe("camera", row.get("fw"))
            rows.add(row["frame_idx"].zfill(6))
    annotated_only = info.data["camera"] == "3.5"
    complete = rows & marked if annotated_only else rows & marked & raw
    info.data.update(camera_stop=(dest / "done").read_text().strip(),
                     annotated_frames=len(rows & marked), paired_frames=len(rows & raw & marked))
    print(f"相机结束原因 {info.data['camera_stop']}，已匹配 {len(complete)} 帧")
    if rows and rows == marked and (annotated_only or raw == rows):
        info.data["sync"] = "copied"
    else:
        print("图片与 CSV 不一致，保留远端目录",file=sys.stderr)
    if info.data["camera_stop"] != "stop":
        info.data["warnings"].append("相机提前结束 " + info.data["camera_stop"])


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
        default=600,
        help="固件当前默认基准占空比（‰），用于判断视觉直道提速/急弯减速，默认 600",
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
        help="退出监控时跳过从 MaixCAM2 同步最新实测帧（默认按编号分次同步）",
    )
    parser.add_argument("--maix-host", default="maixcam2", help="MaixCAM2 SSH 别名，默认 maixcam2")
    parser.add_argument(
        "--maix-record-dir",
        default="/tmp/last_run_frames",
        help="MaixCAM2 端录制目录，默认 /tmp/last_run_frames",
    )
    parser.add_argument("--scenario", choices=("empty-track", "obstacles", "static", "unspecified"),
                        default="unspecified", help="仅标记本次场景，不改变车上策略")
    parser.add_argument("--version", action="version", version="monitor v" + MONITOR_VERSION)
    args = parser.parse_args()
    info = RunInfo(args.out_dir, args.scenario, not args.no_sync_frames)
    print(f"监控 v{MONITOR_VERSION} | {info.path} | {args.scenario}", flush=True)
    recording = False
    status = "interrupted"
    try:
        recording = not args.no_sync_frames and camera_marker(
            args.maix_host, args.maix_record_dir, info.path.name)
        if not args.no_sync_frames and not recording:
            info.data["sync"] = "unconfirmed"
            print("没有收到相机录制确认，本次仅记录串口。", file=sys.stderr)
        elif recording:
            info.data["sync"] = "recording"
            print("相机已开始录制，最长 90 秒。")
        info.save()
        collect(args, info)
        status = "closed"
    except OSError as exc:
        print(f"串口或文件异常，保留已写记录。{exc}", file=sys.stderr)
        return 1
    finally:
        try:
            if recording:
                sync_maixcam2_frames(args.maix_host, args.maix_record_dir, info)
        except (OSError, csv.Error, KeyError, ValueError, AttributeError) as exc:
            info.data["warnings"].append(f"相机同步异常 {exc}")
        finally:
            info.finish(status)
    if args.scenario == "empty-track" and info.data.get("mode") == "shadow":
        # 录制结束后再计算，不占用串口读取时间。
        analyzer = Path(__file__).resolve().parents[2] / "v3.3/tools/review_run.py"
        return subprocess.run([sys.executable, str(analyzer), str(info.path)]).returncode
    return 0


def collect(args, info):
    out_dir = info.path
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

    with raw_log_path.open("x", encoding="utf-8") as raw_f, csv_path.open(
        "x", encoding="utf-8", newline=""
    ) as csv_f, (out_dir / "decisions.csv").open("x", encoding="utf-8", newline="") as ticks:
        decisions = csv.writer(ticks)
        raw_f.write(f"# run={out_dir.name} monitor={MONITOR_VERSION} scenario={args.scenario}\n")
        decisions.writerow([*TICK, *CAPTURE_FIELDS, "monitor"])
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
                *EXTRA, "monitor",
            ]
        )
        try:
            for raw_line in iter_serial_lines(args.port, args.baud):
                if raw_line.startswith("tick "):
                    raw_f.write(raw_line + "\n")
                    parts = raw_line.split()[1:]
                    if len(parts) == len(TICK) + len(CAPTURE_FIELDS):
                        info.observe("nucleo", parts[len(TICK)])
                        decisions.writerow([*parts, MONITOR_VERSION])
                    elif len(parts) == len(TICK) and info.current != "3.3":
                        decisions.writerow([*parts, info.current, *([""] * (len(CAPTURE_FIELDS)-1)), MONITOR_VERSION])
                    else:
                        info.data["bad_ticks"] = info.data.get("bad_ticks", 0) + 1
                    continue
                parsed = parse_frame(raw_line, args.nominal_base)
                if parsed is None:
                    if raw_line.startswith("LINE_FOLLOW_VERSION="):
                        info.observe("nucleo", raw_line.partition("=")[2].split(";")[0].strip())
                    stamp = datetime.now().strftime("%H:%M:%S.%f")[:-3]
                    msg = f"[{stamp}] 事件/原始行: {raw_line}"
                    print(msg, flush=True)
                    raw_f.write(msg + "\n")
                    raw_f.flush()
                    continue

                info.observe("nucleo", parsed["fw"])
                parsed["fw"] = info.current
                mode = parsed["mode"] or ("active" if info.current == "3.2" else "unknown")
                if mode != info.data.get("mode"):
                    info.data["mode"] = mode
                    if mode == "shadow":
                        print("\n空场采集固件，不会避障或因障碍物停车。仅限已清空的赛道。", flush=True)
                    if (mode == "shadow" and args.scenario == "obstacles") or (
                            args.scenario == "empty-track" and mode != "shadow"):
                        warning = f"场景 {args.scenario} 与实机模式 {mode} 不匹配，不要启动。"
                        info.data["warnings"].append(warning)
                        print(warning, file=sys.stderr, flush=True)
                    info.save()
                if parsed["ms"] and parsed["vis_flags"]:
                    decisions.writerow([int(parsed["vis_flags"], 16) if k == "flags"
                                        else int(parsed["raw_hex"], 16) if k == "raw"
                                        else parsed[k] for k in TICK] + [parsed[k] for k in CAPTURE_FIELDS] + [MONITOR_VERSION])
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
                raw_f.write(f"[{parsed['timestamp']}] {raw_line}\n")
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
                        *(parsed[k] for k in EXTRA), MONITOR_VERSION,
                    ]
                )
                if total_frames % 10 == 0:
                    raw_f.flush()
                    csv_f.flush()
                    ticks.flush()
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
            print(f"接收帧龄  ：min={min(fresh_ages)}ms, max={max(fresh_ages)}ms")
        if last_vis_err is not None:
            print(f"CRC 坏帧数：{last_vis_err}")
        if state_transitions:
            timeline = " -> ".join(f"{t} {s}" for t, s in state_transitions)
            print(f"状态时间线：{timeline}")
    print(f"输出目录  ：{out_dir.resolve()}")

    info.data["snapshots"] = total_frames


if __name__ == "__main__":
    raise SystemExit(main())

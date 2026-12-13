#!/usr/bin/env python3
"""在已有固件的独立副本调整绕行参数。必须指定新版本号，默认只构建。"""
import argparse
import hashlib
import json
import re
import shutil
import subprocess
from pathlib import Path

VERSIONS = Path(__file__).resolve().parents[2]
STM32_CLI = (
    "/Users/ch/Library/Application Support/stm32cube/bundles/programmer/"
    "2.24.0+st.1/bin/STM32_Programmer_CLI"
)


def version(value):
    if not re.fullmatch(r"[0-9]+(?:[.][0-9]+){1,2}", value):
        raise argparse.ArgumentTypeError("请使用数字版本，例如 3.2.2")
    return value


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("max_diff", type=int)
    parser.add_argument("total_ticks", type=int)
    parser.add_argument("brake_ms", nargs="?", type=int)
    parser.add_argument("--base", type=version, required=True, help="从哪个主控源码版本派生，例如 3.2")
    parser.add_argument("--new-version", required=True, type=version)
    parser.add_argument("--flash", action="store_true", help="仅在确认已关闭动力、备份及核对目标板后使用")
    args = parser.parse_args()
    max_diff, total_ticks, brake_ms = args.max_diff, args.total_ticks, args.brake_ms
    if not (200 <= max_diff <= 2500 and 2000 <= total_ticks <= 12000
            and (brake_ms is None or 0 <= brake_ms <= 600)):
        parser.error("幅度须在 200–2500，弧长在 2000–12000，刹车时间在 0–600 ms")
    parent = VERSIONS / ("v" + args.base)
    dest = VERSIONS / ("v" + args.new_version)
    if dest.exists():
        parser.error("版本已存在，拒绝覆盖")
    if tuple(map(int, args.new_version.split("."))) <= tuple(map(int, args.base.split("."))):
        parser.error("新版本须高于来源版本")
    if not (parent / "firmware/line_follow_v1/config.h").is_file():
        parser.error("必须选择包含主控源码的版本")
    base = json.loads((parent / "manifest.json").read_text())
    files = {k: v for k,v in base["files"].items() if k.startswith("firmware/")}
    if any(sha(parent / k) != v for k,v in files.items()):
        parser.error("来源固件和版本清单不一致")
    config = Path("firmware/line_follow_v1/config.h")
    code = (parent / config).read_text()
    code, count = re.subn(r'#define LINE_FOLLOW_VERSION "[^"]+"',
                          f'#define LINE_FOLLOW_VERSION "{args.new_version}"', code)
    if count != 1:
        parser.error("无法确定版本字段")
    code, n1 = re.subn(
        r"#define\s+AVOID_SIN_MAX_DIFF_TICKS\s+\d+",
        f"#define AVOID_SIN_MAX_DIFF_TICKS {max_diff}",
        code,
    )
    code, n2 = re.subn(
        r"#define\s+AVOID_SIN_TOTAL_TICKS\s+\d+",
        f"#define AVOID_SIN_TOTAL_TICKS {total_ticks}",
        code,
    )
    if n1 != 1 or n2 != 1:
        print("错误: 未在 config.h 中找到 AVOID_SIN_MAX_DIFF_TICKS 或 AVOID_SIN_TOTAL_TICKS")
        return 1

    if brake_ms is not None:
        code, n3 = re.subn(
            r"#define\s+AVOID_SIN_BRAKE_MS\s+\d+U?",
            f"#define AVOID_SIN_BRAKE_MS {brake_ms}U",
            code,
        )
        if n3 != 1:
            print("错误: 未在 config.h 中找到 AVOID_SIN_BRAKE_MS")
            return 1

    # 独占创建新目录，重复调用或并发启动不能覆盖已有版本。
    dest.mkdir(exist_ok=False)
    for k in files:
        target = dest / k
        target.parent.mkdir(exist_ok=True, parents=True)
        if Path(k) == config:
            target.write_text(code, encoding="utf-8")
        else:
            shutil.copy2(parent / k, target)
    fw = dest / config.parent
    subprocess.run(["sh", str(fw / "build.sh")], check=True)
    binary = fw / "build/nucleo_line_follow_v1.bin"
    manifest = dict(version=args.new_version, parent=args.base, nucleo=args.new_version,
                    camera=base["camera"], tuner="3.2.1", nucleo_bin_sha256=sha(binary),
                    files={k:sha(dest / k) for k in files})
    (dest / "manifest.json").write_text(json.dumps(manifest, indent=2) + "\n")
    print(f"已从 v{args.base} 创建主控 v{args.new_version}，相机沿用 v{base['camera']}。")
    print(binary, sha(binary))
    if not args.flash:
        print("已构建，未烧录。")
        return 0
    subprocess.run([STM32_CLI, "-c", "port=SWD", "mode=UR", "freq=100",
                    "-w", str(binary), "0x08000000", "-v", "-rst"], check=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

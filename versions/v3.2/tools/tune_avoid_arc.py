#!/usr/bin/env python3
"""一键修改连续正弦绕障参数（偏转幅度 max_diff、总弧长 total_ticks、可选急刹时长 brake_ms），自动编译并烧录主固件。"""

import hashlib
import re
import shutil
import subprocess
import sys
from pathlib import Path

PROJECT_ROOT = Path(__file__).resolve().parent.parent
FW_DIR = PROJECT_ROOT / "firmware" / "line_follow_v1"
CONFIG_H = FW_DIR / "config.h"
BUILD_SH = FW_DIR / "build.sh"
BIN_SRC = FW_DIR / "build" / "nucleo_line_follow_v1.bin"
TMP_BIN = Path("/tmp/line_follow_v1_tuned.bin")
STM32_CLI = (
    "/Users/ch/Library/Application Support/stm32cube/bundles/programmer/"
    "2.24.0+st.1/bin/STM32_Programmer_CLI"
)


def main() -> int:
    if len(sys.argv) not in (3, 4):
        print("用法: python3 tools/tune_avoid_arc.py <偏转幅度max_diff> <总弧长total_ticks> [急刹毫秒brake_ms]")
        print("示例: python3 tools/tune_avoid_arc.py 900 5600")
        print("      python3 tools/tune_avoid_arc.py 880 5500 180")
        return 1

    try:
        max_diff = int(sys.argv[1])
        total_ticks = int(sys.argv[2])
        brake_ms = int(sys.argv[3]) if len(sys.argv) == 4 else None
    except ValueError:
        print("错误: 所有参数必须为整数")
        return 1

    if not (200 <= max_diff <= 2500):
        print("错误: max_diff 建议在 200..2500 之间")
        return 1
    if not (2000 <= total_ticks <= 12000):
        print("错误: total_ticks 建议在 2000..12000 之间")
        return 1
    if brake_ms is not None and not (0 <= brake_ms <= 600):
        print("错误: brake_ms 建议在 0..600 之间")
        return 1

    code = CONFIG_H.read_text(encoding="utf-8")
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

    CONFIG_H.write_text(code, encoding="utf-8")
    brake_desc = f", brake_ms={brake_ms}ms" if brake_ms is not None else ""
    print(f"已更新 config.h: max_diff={max_diff}, total_ticks={total_ticks}{brake_desc}")

    print("正在编译 firmware/line_follow_v1 ...")
    subprocess.run(["sh", str(BUILD_SH)], check=True)
    shutil.copy2(BIN_SRC, TMP_BIN)

    sha = hashlib.sha256(TMP_BIN.read_bytes()).hexdigest()[:16]
    print(f"编译完成 ({TMP_BIN.stat().st_size} B, sha256={sha}...)，正在烧录 NUCLEO ...")
    subprocess.run(
        [
            STM32_CLI,
            "-c",
            "port=SWD",
            "mode=UR",
            "freq=100",
            "-w",
            str(TMP_BIN),
            "0x08000000",
            "-v",
            "-rst",
        ],
        check=True,
    )
    print(f"\n烧录校验完成！当前绕弧参数：max_diff={max_diff}, total_ticks={total_ticks}{brake_desc}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

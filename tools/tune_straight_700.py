#!/usr/bin/env python3
"""一键修改右轮补偿百分比（如 2 表示右轮*1.02，-5.5 表示右轮*0.945）、编译并烧录 straight_700_test 固件。"""

import hashlib
import os
import re
import subprocess
import sys
from pathlib import Path

BASE_DUTY = 700
PROJECT_ROOT = Path(__file__).resolve().parent.parent
TEST_DIR = PROJECT_ROOT / "firmware" / "straight_700_test"
MAIN_C = TEST_DIR / "main.c"
BUILD_DIR = TEST_DIR / "build"
STARTUP_S = PROJECT_ROOT / "firmware" / "uart_link_test" / "startup.S"
LINKER_LD = PROJECT_ROOT / "firmware" / "uart_link_test" / "linker.ld"
TMP_BIN = Path("/tmp/straight_700_test_tuned.bin")
STM32_CLI = (
    "/Users/ch/Library/Application Support/stm32cube/bundles/programmer/"
    "2.24.0+st.1/bin/STM32_Programmer_CLI"
)


def main() -> int:
    if len(sys.argv) != 2:
        print("用法: python3 tools/tune_straight_700.py <右轮补偿百分比>")
        print("示例: python3 tools/tune_straight_700.py 2      # 右轮 = 700 * 1.02 = 714")
        print("      python3 tools/tune_straight_700.py -6.5   # 右轮 = 700 * 0.935 = 655（修左偏）")
        return 1

    try:
        comp_pct = float(sys.argv[1])
    except ValueError:
        print(f"错误: '{sys.argv[1]}' 不是合法数字")
        return 1

    right_duty = int(round(BASE_DUTY * (1.0 + comp_pct / 100.0)))
    right_duty = max(0, min(1000, right_duty))

    print(f"基准左轮: {BASE_DUTY}‰ | 右轮补偿: {comp_pct:+.2f}% -> 右轮: {right_duty}‰")

    code = MAIN_C.read_text(encoding="utf-8")
    # 替换或写入左右轮占空比宏
    if "TEST_RIGHT_DUTY_PERMILLE" in code:
        code = re.sub(
            r"#define TEST_RIGHT_DUTY_PERMILLE\s+\d+",
            f"#define TEST_RIGHT_DUTY_PERMILLE {right_duty}",
            code,
        )
    else:
        code = code.replace(
            "#define TEST_STRAIGHT_DUTY_PERMILLE 700",
            f"#define TEST_STRAIGHT_DUTY_PERMILLE {BASE_DUTY}\n#define TEST_RIGHT_DUTY_PERMILLE {right_duty}",
        )
        code = code.replace(
            "int16_t right = TEST_STRAIGHT_DUTY_PERMILLE;",
            "int16_t right = TEST_RIGHT_DUTY_PERMILLE;",
        )
    MAIN_C.write_text(code, encoding="utf-8")

    BUILD_DIR.mkdir(parents=True, exist_ok=True)
    print("正在交叉编译 straight_700_test ...")
    subprocess.run(
        [
            "arm-none-eabi-gcc",
            "-mcpu=cortex-m4",
            "-mthumb",
            "-Os",
            "-ffreestanding",
            "-Wall",
            "-Wextra",
            "-I",
            str(TEST_DIR),
            "-c",
            str(MAIN_C),
            "-o",
            str(BUILD_DIR / "main.o"),
        ],
        check=True,
    )
    subprocess.run(
        [
            "arm-none-eabi-gcc",
            "-mcpu=cortex-m4",
            "-mthumb",
            "-nostdlib",
            "-Wl,--gc-sections",
            "-T",
            str(LINKER_LD),
            str(BUILD_DIR / "startup.o"),
            str(BUILD_DIR / "main.o"),
            str(BUILD_DIR / "board.o"),
            str(BUILD_DIR / "vision_uart.o"),
            str(BUILD_DIR / "motor_driver.o"),
            "-o",
            str(BUILD_DIR / "straight_700_test.elf"),
        ],
        check=True,
    )
    subprocess.run(
        [
            "arm-none-eabi-objcopy",
            "-O",
            "binary",
            str(BUILD_DIR / "straight_700_test.elf"),
            str(TMP_BIN),
        ],
        check=True,
    )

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
    print(f"\n烧录校验完成！当前设置：左轮={BASE_DUTY}‰，右轮={right_duty}‰（补偿 {comp_pct:+.2f}%）。按 B1 即可直行 3 秒。")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

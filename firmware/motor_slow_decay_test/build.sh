#!/bin/sh
set -eu

# 中文注释：构建左右轮单路慢衰减（驱动<->刹车）10kHz PWM 死区对照固件；只编译，不烧录。
SCRIPT_DIR=$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)
OUT_DIR="$SCRIPT_DIR/build"
mkdir -p "$OUT_DIR"

arm-none-eabi-gcc -mcpu=cortex-m4 -mthumb -O2 -Wall -Wextra -Werror \
    -ffreestanding -fdata-sections -ffunction-sections \
    -c "$SCRIPT_DIR/../uart_link_test/startup.S" -o "$OUT_DIR/startup.o"
arm-none-eabi-gcc -mcpu=cortex-m4 -mthumb -O2 -Wall -Wextra -Werror \
    -ffreestanding -fdata-sections -ffunction-sections \
    -c "$SCRIPT_DIR/main.c" -o "$OUT_DIR/main.o"
arm-none-eabi-gcc -mcpu=cortex-m4 -mthumb -nostdlib \
    -Wl,--gc-sections -Wl,-Map="$OUT_DIR/nucleo_motor_slow_decay_test.map" \
    -T "$SCRIPT_DIR/../uart_link_test/linker.ld" \
    "$OUT_DIR/startup.o" "$OUT_DIR/main.o" -o "$OUT_DIR/nucleo_motor_slow_decay_test.elf"
arm-none-eabi-objcopy -O binary "$OUT_DIR/nucleo_motor_slow_decay_test.elf" \
    "$OUT_DIR/nucleo_motor_slow_decay_test.bin"
arm-none-eabi-size "$OUT_DIR/nucleo_motor_slow_decay_test.elf"

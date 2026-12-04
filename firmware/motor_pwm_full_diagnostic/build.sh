#!/bin/sh
set -eu

# 中文注释：编译逐路 100% PWM 复用路径测试固件，不会连接或烧录 NUCLEO。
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
    -Wl,--gc-sections -Wl,-Map="$OUT_DIR/nucleo_motor_pwm_full_diagnostic.map" \
    -T "$SCRIPT_DIR/../uart_link_test/linker.ld" \
    "$OUT_DIR/startup.o" "$OUT_DIR/main.o" -o "$OUT_DIR/nucleo_motor_pwm_full_diagnostic.elf"
arm-none-eabi-objcopy -O binary "$OUT_DIR/nucleo_motor_pwm_full_diagnostic.elf" \
    "$OUT_DIR/nucleo_motor_pwm_full_diagnostic.bin"
arm-none-eabi-size "$OUT_DIR/nucleo_motor_pwm_full_diagnostic.elf"

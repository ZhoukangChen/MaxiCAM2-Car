#!/bin/sh
set -eu

# 中文注释：只编译 UART4 接收诊断固件，不会连接或烧录 NUCLEO。
SCRIPT_DIR=$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)
OUT_DIR="$SCRIPT_DIR/build"
mkdir -p "$OUT_DIR"

COMMON_FLAGS="-std=c11 -mcpu=cortex-m4 -mthumb -O2 -Wall -Wextra -Werror -ffreestanding -fdata-sections -ffunction-sections"

arm-none-eabi-gcc $COMMON_FLAGS -I"$SCRIPT_DIR/../line_follow_v1" \
    -c "$SCRIPT_DIR/../uart_link_test/startup.S" -o "$OUT_DIR/startup.o"
arm-none-eabi-gcc $COMMON_FLAGS -I"$SCRIPT_DIR/../line_follow_v1" \
    -c "$SCRIPT_DIR/../line_follow_v1/board.c" -o "$OUT_DIR/board.o"
arm-none-eabi-gcc $COMMON_FLAGS -I"$SCRIPT_DIR/../line_follow_v1" \
    -c "$SCRIPT_DIR/main.c" -o "$OUT_DIR/main.o"

arm-none-eabi-gcc -mcpu=cortex-m4 -mthumb -nostdlib \
    -Wl,--gc-sections -Wl,-Map="$OUT_DIR/nucleo_uart4_receive_diagnostic.map" \
    -T "$SCRIPT_DIR/../uart_link_test/linker.ld" \
    "$OUT_DIR/startup.o" "$OUT_DIR/board.o" "$OUT_DIR/main.o" \
    -o "$OUT_DIR/nucleo_uart4_receive_diagnostic.elf"
arm-none-eabi-objcopy -O binary "$OUT_DIR/nucleo_uart4_receive_diagnostic.elf" \
    "$OUT_DIR/nucleo_uart4_receive_diagnostic.bin"
arm-none-eabi-size "$OUT_DIR/nucleo_uart4_receive_diagnostic.elf"

#!/bin/sh
set -eu

# 中文注释：构建独立的八路循线固件，不会烧录到 NUCLEO。
SCRIPT_DIR=$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)
OUT_DIR="$SCRIPT_DIR/build"
mkdir -p "$OUT_DIR"

COMMON_FLAGS="-std=c11 -mcpu=cortex-m4 -mthumb -O2 -Wall -Wextra -Werror -ffreestanding -fdata-sections -ffunction-sections"

arm-none-eabi-gcc $COMMON_FLAGS -c "$SCRIPT_DIR/startup.S" \
    -o "$OUT_DIR/startup.o"
for source in board line_sensor motor_driver encoder obstacle line_control vision_uart main; do
    arm-none-eabi-gcc $COMMON_FLAGS -c "$SCRIPT_DIR/$source.c" \
        -o "$OUT_DIR/$source.o"
done

arm-none-eabi-gcc -mcpu=cortex-m4 -mthumb -nostdlib \
    -Wl,--gc-sections -Wl,-Map="$OUT_DIR/nucleo_v3_3_empty_track.map" \
    -T "$SCRIPT_DIR/../uart_link_test/linker.ld" \
    "$OUT_DIR/startup.o" "$OUT_DIR/board.o" "$OUT_DIR/line_sensor.o" \
    "$OUT_DIR/motor_driver.o" "$OUT_DIR/encoder.o" "$OUT_DIR/obstacle.o" "$OUT_DIR/line_control.o" "$OUT_DIR/vision_uart.o" "$OUT_DIR/main.o" \
    -o "$OUT_DIR/nucleo_v3_3_empty_track.elf"
arm-none-eabi-objcopy -O binary "$OUT_DIR/nucleo_v3_3_empty_track.elf" \
    "$OUT_DIR/nucleo_v3_3_empty_track.bin"
arm-none-eabi-size "$OUT_DIR/nucleo_v3_3_empty_track.elf"

#ifndef LINE_FOLLOW_BOARD_H
#define LINE_FOLLOW_BOARD_H

#include <stdint.h>

/* 中文注释：板级初始化、节拍、调试串口和 NUCLEO 用户按钮接口。 */
uint32_t board_tx_drops(void);
void board_init(void);
uint32_t board_millis(void);
void board_delay_ms(uint32_t duration_ms);
uint8_t board_start_button_pressed(void);
void board_led_set(uint8_t on);
void board_log_text(const char *text);
void board_log_hex8(uint8_t value);
void board_log_u32(uint32_t value);
void board_log_i32(int32_t value);

#endif

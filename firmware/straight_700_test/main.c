#include "board.h"
#include "motor_driver.h"

#include <stdint.h>

/* 中文注释：占空比 700‰ 慢衰减纯直线行驶测试固件（复用 line_follow_v1 相同 PWM 驱动，按 B1 跑 3 秒自动停）。 */
#define TEST_STRAIGHT_DUTY_PERMILLE 700
#define TEST_RIGHT_DUTY_PERMILLE 560
#define TEST_RUN_DURATION_MS 3000U

int main(void)
{
    board_init();
    motor_driver_init_safe();

    board_log_text("STRAIGHT_700_TEST ready; press B1 to run 3s at 700/700 permille\r\n");

    uint8_t running = 0U;
    uint32_t run_started_ms = 0U;
    uint8_t btn_prev = 0U;

    while (1) {
        const uint32_t now = board_millis();
        const uint8_t btn_now = board_start_button_pressed();
        const uint8_t btn_pressed_edge = (uint8_t)(btn_now != 0U && btn_prev == 0U);
        btn_prev = btn_now;

        if (running == 0U) {
            motor_coast();
            if (btn_pressed_edge != 0U) {
                running = 1U;
                run_started_ms = now;
                board_log_text("RUN_START duty=700/700 for 3000ms\r\n");
            }
        } else {
            if ((uint32_t)(now - run_started_ms) >= TEST_RUN_DURATION_MS || btn_pressed_edge != 0U) {
                motor_coast();
                running = 0U;
                board_log_text("RUN_STOP; motors coast; press B1 to repeat\r\n");
            } else {
                int16_t left = TEST_STRAIGHT_DUTY_PERMILLE;
                int16_t right = TEST_RIGHT_DUTY_PERMILLE;
                motor_drive_signed(&left, &right);
            }
        }

        while ((uint32_t)(board_millis() - now) < 20U) {
        }
    }
}

#include "board.h"
#include "motor_driver.h"

#include <stdint.h>

#define REG32(addr) (*(volatile uint32_t *)(uintptr_t)(addr))

#define RCC_AHB1ENR REG32(0x40023830U)
#define RCC_APB1ENR REG32(0x40023840U)
#define RCC_APB2ENR REG32(0x40023844U)

#define GPIOA_MODER REG32(0x40020000U)
#define GPIOA_PUPDR REG32(0x4002000CU)
#define GPIOA_AFRH  REG32(0x40020024U)

#define GPIOB_MODER REG32(0x40020400U)
#define GPIOB_PUPDR REG32(0x4002040CU)
#define GPIOB_AFRL  REG32(0x40020420U)

#define TIM1_CR1   REG32(0x40010000U)
#define TIM1_SMCR  REG32(0x40010008U)
#define TIM1_CCMR1 REG32(0x40010018U)
#define TIM1_CCER  REG32(0x40010020U)
#define TIM1_CNT   REG32(0x40010024U)
#define TIM1_ARR   REG32(0x4001002CU)

#define TIM4_CR1   REG32(0x40000800U)
#define TIM4_SMCR  REG32(0x40000808U)
#define TIM4_CCMR1 REG32(0x40000818U)
#define TIM4_CCER  REG32(0x40000820U)
#define TIM4_CNT   REG32(0x40000824U)
#define TIM4_ARR   REG32(0x4000082CU)

/* 编码器 PID 闭环直行 3 秒测试参数（100 Hz，Kp=3, Ki=1/20, Kd=4，消除稳态偏航） */
#define ENC_STR_BASE_PWM     600
#define ENC_SYNC_KP          3
#define ENC_SYNC_KI_DIV      20
#define ENC_SYNC_KD          4
#define ENC_SYNC_I_LIMIT     4000
#define TEST_RUN_DURATION_MS 3000U

static void encoder_init(void)
{
    RCC_AHB1ENR |= (1U << 0) | (1U << 1);
    RCC_APB2ENR |= (1U << 0);
    RCC_APB1ENR |= (1U << 2);
    (void)RCC_APB1ENR;

    /* PA8/PA9 -> TIM1_CH1/CH2 (AF1) 左轮编码器 */
    GPIOA_MODER = (GPIOA_MODER & ~((3U << 16) | (3U << 18))) | (2U << 16) | (2U << 18);
    GPIOA_PUPDR = (GPIOA_PUPDR & ~((3U << 16) | (3U << 18))) | (1U << 16) | (1U << 18);
    GPIOA_AFRH  = (GPIOA_AFRH  & ~((15U << 0) | (15U << 4))) | (1U << 0)  | (1U << 4);

    /* PB6/PB7 -> TIM4_CH1/CH2 (AF2) 右轮编码器 */
    GPIOB_MODER = (GPIOB_MODER & ~((3U << 12) | (3U << 14))) | (2U << 12) | (2U << 14);
    GPIOB_PUPDR = (GPIOB_PUPDR & ~((3U << 12) | (3U << 14))) | (1U << 12) | (1U << 14);
    GPIOB_AFRL  = (GPIOB_AFRL  & ~((15U << 24) | (15U << 28))) | (2U << 24) | (2U << 28);

    TIM1_CR1 = 0U; TIM1_ARR = 0xFFFFU;
    TIM1_CCMR1 = (1U << 0) | (1U << 8) | (3U << 4) | (3U << 12);
    TIM1_CCER = 0U; TIM1_SMCR = 3U; TIM1_CNT = 0U; TIM1_CR1 = 1U;

    TIM4_CR1 = 0U; TIM4_ARR = 0xFFFFU;
    TIM4_CCMR1 = (1U << 0) | (1U << 8) | (3U << 4) | (3U << 12);
    TIM4_CCER = 0U; TIM4_SMCR = 3U; TIM4_CNT = 0U; TIM4_CR1 = 1U;
}

static int16_t clamp_pwm(int32_t v, int16_t lo, int16_t hi)
{
    if (v < lo) return lo;
    if (v > hi) return hi;
    return (int16_t)v;
}

static int32_t clamp_i32(int32_t v, int32_t lo, int32_t hi)
{
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

int main(void)
{
    board_init();
    motor_driver_init_safe();
    encoder_init();

    board_log_text("ENC_STRAIGHT_3S_PID ready; press B1 to run PID straight for 3000ms\r\n");

    uint8_t running = 0U;
    uint32_t run_started_ms = 0U;
    uint8_t btn_prev = 0U;

    uint16_t prev_l = (uint16_t)TIM1_CNT;
    uint16_t prev_r = (uint16_t)TIM4_CNT;
    int32_t total_l = 0;
    int32_t total_r = 0;
    int32_t err_i = 0;
    int32_t prev_err = 0;

    while (1) {
        const uint32_t now = board_millis();
        const uint16_t cur_l = (uint16_t)TIM1_CNT;
        const uint16_t cur_r = (uint16_t)TIM4_CNT;
        const int16_t dl = (int16_t)(cur_l - prev_l);
        /* 右轮镜像安装，向前为负脉冲，取反统一为前进正值 */
        const int16_t dr = (int16_t)(-(int16_t)(cur_r - prev_r));
        prev_l = cur_l;
        prev_r = cur_r;

        const uint8_t btn_now = board_start_button_pressed();
        const uint8_t btn_edge = (uint8_t)(btn_now != 0U && btn_prev == 0U);
        btn_prev = btn_now;

        if (running == 0U) {
            motor_coast();
            if (btn_edge != 0U) {
                running = 1U;
                run_started_ms = now;
                total_l = 0;
                total_r = 0;
                err_i = 0;
                prev_err = 0;
                board_log_text("RUN_START PID straight 3000ms\r\n");
            }
        } else {
            total_l += dl;
            total_r += dr;
            if ((uint32_t)(now - run_started_ms) >= TEST_RUN_DURATION_MS || btn_edge != 0U) {
                motor_coast();
                running = 0U;
                board_log_text("RUN_STOP L=");
                board_log_i32(total_l);
                board_log_text(" R=");
                board_log_i32(total_r);
                board_log_text(" diff=");
                board_log_i32(total_l - total_r);
                board_log_text(" err_i=");
                board_log_i32(err_i);
                board_log_text("\r\n");
            } else {
                const int32_t err = total_l - total_r;
                err_i = clamp_i32(err_i + err, -ENC_SYNC_I_LIMIT, ENC_SYNC_I_LIMIT);
                const int32_t d_err = err - prev_err;
                prev_err = err;

                const int32_t corr = (err * ENC_SYNC_KP) + (err_i / ENC_SYNC_KI_DIV) + (d_err * ENC_SYNC_KD);
                int16_t l_cmd = clamp_pwm(ENC_STR_BASE_PWM - corr, 200, 900);
                int16_t r_cmd = clamp_pwm(ENC_STR_BASE_PWM + corr, 200, 900);
                motor_drive_signed(&l_cmd, &r_cmd);
            }
        }

        while ((uint32_t)(board_millis() - now) < 10U) {
        }
    }
}

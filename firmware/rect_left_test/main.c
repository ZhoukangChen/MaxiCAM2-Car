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

/*
 * 连续平滑正弦弧线演示（无分段棱角）：
 * 全程按编码器进度 p∈[0,1]，令目标轮差 (R - L) = D_MAX * sin(2*pi*p)：
 * p=0..0.25 丝滑左偏 -> p=0.5 平行赛道达最大侧移 -> p=0.75 丝滑右切 -> p=1.0 回正回线。
 */
#define ARC_TOTAL_AVG_TICKS 4600
#define ARC_MAX_DIFF_TICKS  820
#define ARC_BASE_PWM        580
#define ARC_PID_KP          2
#define ARC_PID_KI_DIV      15
#define ARC_PID_KD          3
#define ARC_PID_I_LIMIT     3600

/* 33 点 sin(2*pi*i/32) * 1000 查找表 */
static const int16_t kSinTab[33] = {
       0,  195,  383,  556,  707,  831,  924,  981,
    1000,  981,  924,  831,  707,  556,  383,  195,
       0, -195, -383, -556, -707, -831, -924, -981,
   -1000, -981, -924, -831, -707, -556, -383, -195,
       0
};

static int32_t sin_2pi_permille(int32_t p_permille)
{
    if (p_permille <= 0) return 0;
    if (p_permille >= 1000) return 0;
    const int32_t scaled = p_permille * 32;
    const int32_t idx = scaled / 1000;
    const int32_t rem = scaled % 1000;
    const int32_t y0 = kSinTab[idx];
    const int32_t y1 = kSinTab[idx + 1];
    return y0 + ((y1 - y0) * rem) / 1000;
}

static void encoder_init(void)
{
    RCC_AHB1ENR |= (1U << 0) | (1U << 1);
    RCC_APB2ENR |= (1U << 0);
    RCC_APB1ENR |= (1U << 2);
    (void)RCC_APB1ENR;

    GPIOA_MODER = (GPIOA_MODER & ~((3U << 16) | (3U << 18))) | (2U << 16) | (2U << 18);
    GPIOA_PUPDR = (GPIOA_PUPDR & ~((3U << 16) | (3U << 18))) | (1U << 16) | (1U << 18);
    GPIOA_AFRH  = (GPIOA_AFRH  & ~((15U << 0) | (15U << 4))) | (1U << 0)  | (1U << 4);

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

    board_log_text("SMOOTH_SIN_ARC_DEMO ready; press B1 for continuous left cosine arc\r\n");

    uint8_t running = 0U;
    uint8_t btn_prev = 0U;

    uint16_t prev_l = (uint16_t)TIM1_CNT;
    uint16_t prev_r = (uint16_t)TIM4_CNT;
    int32_t seg_l = 0;
    int32_t seg_r = 0;
    int32_t err_i = 0;
    int32_t prev_err = 0;

    while (1) {
        const uint32_t now = board_millis();
        const uint16_t cur_l = (uint16_t)TIM1_CNT;
        const uint16_t cur_r = (uint16_t)TIM4_CNT;
        const int16_t dl = (int16_t)(cur_l - prev_l);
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
                seg_l = 0; seg_r = 0; err_i = 0; prev_err = 0;
                board_log_text("START SMOOTH_LEFT_ARC\r\n");
            }
        } else if (btn_edge != 0U) {
            motor_coast();
            running = 0U;
            board_log_text("ABORT by B1\r\n");
        } else {
            seg_l += dl;
            seg_r += dr;
            const int32_t avg = (seg_l + seg_r) / 2;

            if (avg >= ARC_TOTAL_AVG_TICKS) {
                motor_coast();
                running = 0U;
                board_log_text("DONE SMOOTH_LEFT_ARC L=");
                board_log_i32(seg_l);
                board_log_text(" R=");
                board_log_i32(seg_r);
                board_log_text(" diff=");
                board_log_i32(seg_r - seg_l);
                board_log_text("\r\n");
            } else {
                const int32_t p = (avg <= 0) ? 0 : (avg * 1000) / ARC_TOTAL_AVG_TICKS;
                const int32_t target_diff = (ARC_MAX_DIFF_TICKS * sin_2pi_permille(p)) / 1000;
                /* err > 0 表示右轮领先不够（需要更向左弯：减左加右） */
                const int32_t err = target_diff - (seg_r - seg_l);
                err_i = clamp_i32(err_i + err, -ARC_PID_I_LIMIT, ARC_PID_I_LIMIT);
                const int32_t d_err = err - prev_err;
                prev_err = err;

                const int32_t corr = (err * ARC_PID_KP) + (err_i / ARC_PID_KI_DIV) + (d_err * ARC_PID_KD);
                int16_t l_cmd = clamp_pwm(ARC_BASE_PWM - corr, 150, 900);
                int16_t r_cmd = clamp_pwm(ARC_BASE_PWM + corr, 150, 900);
                motor_drive_signed(&l_cmd, &r_cmd);
            }
        }

        while ((uint32_t)(board_millis() - now) < 10U) {
        }
    }
}

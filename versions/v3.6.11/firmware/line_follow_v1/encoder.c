#include "encoder.h"
#include "config.h"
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

/* 40 Hz 主循环下的编码器比例同步 PID 参数（初值，待赛道微调） */
#define ENC_RATIO_KP      2
#define ENC_RATIO_KI_DIV  12
#define ENC_RATIO_KD      2
#define ENC_RATIO_I_LIMIT 3600

static int16_t last_dl, last_dr;
void encoder_delta(int16_t *left, int16_t *right)
{
    *left = last_dl;
    *right = last_dr;
}

static uint16_t g_prev_l_cnt;
static uint16_t g_prev_r_cnt;
static int32_t g_seg_l;
static int32_t g_seg_r;
static int32_t g_err_i;
static int32_t g_prev_err;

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

void encoder_init(void)
{
    RCC_AHB1ENR |= (1U << 0) | (1U << 1);
    RCC_APB2ENR |= (1U << 0);
    RCC_APB1ENR |= (1U << 2);
    (void)RCC_APB1ENR;

    /* PA8/PA9 -> TIM1_CH1/CH2 (AF1) 左轮编码器（正转+1780脉冲/圈） */
    GPIOA_MODER = (GPIOA_MODER & ~((3U << 16) | (3U << 18))) | (2U << 16) | (2U << 18);
    GPIOA_PUPDR = (GPIOA_PUPDR & ~((3U << 16) | (3U << 18))) | (1U << 16) | (1U << 18);
    GPIOA_AFRH  = (GPIOA_AFRH  & ~((15U << 0) | (15U << 4))) | (1U << 0)  | (1U << 4);

    /* PB6/PB7 -> TIM4_CH1/CH2 (AF2) 右轮编码器（硬件镜像，软件取反后正转+1765脉冲/圈） */
    GPIOB_MODER = (GPIOB_MODER & ~((3U << 12) | (3U << 14))) | (2U << 12) | (2U << 14);
    GPIOB_PUPDR = (GPIOB_PUPDR & ~((3U << 12) | (3U << 14))) | (1U << 12) | (1U << 14);
    GPIOB_AFRL  = (GPIOB_AFRL  & ~((15U << 24) | (15U << 28))) | (2U << 24) | (2U << 28);

    TIM1_CR1 = 0U;
    TIM1_ARR = 0xFFFFU;
    TIM1_CCMR1 = (1U << 0) | (1U << 8) | (3U << 4) | (3U << 12);
    TIM1_CCER = 0U;
    TIM1_SMCR = 3U;
    TIM1_CNT = 0U;
    TIM1_CR1 = 1U;

    TIM4_CR1 = 0U;
    TIM4_ARR = 0xFFFFU;
    TIM4_CCMR1 = (1U << 0) | (1U << 8) | (3U << 4) | (3U << 12);
    TIM4_CCER = 0U;
    TIM4_SMCR = 3U;
    TIM4_CNT = 0U;
    TIM4_CR1 = 1U;

    g_prev_l_cnt = (uint16_t)TIM1_CNT;
    g_prev_r_cnt = (uint16_t)TIM4_CNT;
    encoder_reset_segment();
}

void encoder_poll(void)
{
    const uint16_t cur_l = (uint16_t)TIM1_CNT;
    const uint16_t cur_r = (uint16_t)TIM4_CNT;
    const int16_t dl = (int16_t)(cur_l - g_prev_l_cnt);
    const int16_t dr = (int16_t)(-(int16_t)(cur_r - g_prev_r_cnt));
    g_prev_l_cnt = cur_l;
    g_prev_r_cnt = cur_r;
    last_dl = dl;
    last_dr = dr;
    g_seg_l += dl;
    g_seg_r += dr;
}

void encoder_reset_segment(void)
{
    g_seg_l = 0;
    g_seg_r = 0;
    g_err_i = 0;
    g_prev_err = 0;
}

void encoder_get_segment(int32_t *left_ticks, int32_t *right_ticks)
{
    if (left_ticks != 0) *left_ticks = g_seg_l;
    if (right_ticks != 0) *right_ticks = g_seg_r;
}

void encoder_drive_ratio(int16_t base_pwm, int32_t ratio_l, int32_t ratio_r,
                         int16_t *left_duty, int16_t *right_duty)
{
    const int32_t err = (g_seg_l * ratio_r - g_seg_r * ratio_l) / 100;
    g_err_i = clamp_i32(g_err_i + err, -ENC_RATIO_I_LIMIT, ENC_RATIO_I_LIMIT);
    const int32_t d_err = err - g_prev_err;
    g_prev_err = err;

    const int32_t corr = (err * ENC_RATIO_KP) + (g_err_i / ENC_RATIO_KI_DIV) + (d_err * ENC_RATIO_KD);
    const int32_t l_base = ((int32_t)base_pwm * ratio_l) / 100;
    const int32_t r_base = ((int32_t)base_pwm * ratio_r) / 100;

    *left_duty = clamp_pwm(l_base - corr, 120, 900);
    *right_duty = clamp_pwm(r_base + corr, 120, 900);
    motor_drive_signed(left_duty, right_duty);
}

/* 避障弧和前进找线共用连续的轮速指令。换段不清除实际输出历史。 */
static int16_t last_l, last_r;
void arc_reset_output(void) { last_l = last_r = 0; }

static int16_t slew(int16_t prev, int16_t desired)
{
    return clamp_pwm(desired, prev-ARC_STEP, prev+ARC_STEP);
}
void arc_drive(int16_t *l, int16_t *r)
{
    *l = slew(last_l,*l);
    *r = slew(last_r,*r);
    motor_drive_signed(l,r);
    last_l = *l;
    last_r = *r;
}
void encoder_drive_diff(int16_t pwm, int32_t target, int16_t *l, int16_t *r)
{
    const int32_t error = target - (g_seg_r - g_seg_l);
    const int32_t pd = ARC_KP*error + ARC_KD*(error-g_prev_err);
    g_prev_err = error;
    if ((pd < ARC_CORR_MAX || error < 0) && (pd > -ARC_CORR_MAX || error > 0))
        g_err_i = clamp_i32(g_err_i+error,-ENC_RATIO_I_LIMIT,ENC_RATIO_I_LIMIT);
    int32_t corr = clamp_i32(pd+g_err_i/ARC_KI_DIV,-ARC_CORR_MAX,ARC_CORR_MAX);
    *l = clamp_pwm(pwm-corr,120,900);
    *r = clamp_pwm(pwm+corr,120,900);
    arc_drive(l,r);
}

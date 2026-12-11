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

/* 中文注释：TIM1（PA8=CH1, PA9=CH2, AF1）读取左轮正交编码器。 */
#define TIM1_CR1   REG32(0x40010000U)
#define TIM1_SMCR  REG32(0x40010008U)
#define TIM1_CCMR1 REG32(0x40010018U)
#define TIM1_CCER  REG32(0x40010020U)
#define TIM1_CNT   REG32(0x40010024U)
#define TIM1_ARR   REG32(0x4001002CU)

/* 中文注释：TIM4（PB6=CH1, PB7=CH2, AF2）读取右轮正交编码器。 */
#define TIM4_CR1   REG32(0x40000800U)
#define TIM4_SMCR  REG32(0x40000808U)
#define TIM4_CCMR1 REG32(0x40000818U)
#define TIM4_CCER  REG32(0x40000820U)
#define TIM4_CNT   REG32(0x40000824U)
#define TIM4_ARR   REG32(0x4000082CU)

static void encoder_init(void)
{
    RCC_AHB1ENR |= (1U << 0) | (1U << 1); /* GPIOA, GPIOB */
    RCC_APB2ENR |= (1U << 0);             /* TIM1 */
    RCC_APB1ENR |= (1U << 2);             /* TIM4 */
    (void)RCC_APB1ENR;

    /* PA8, PA9 -> AF1 (TIM1_CH1/CH2), 上拉输入 */
    GPIOA_MODER = (GPIOA_MODER & ~((3U << 16) | (3U << 18))) | (2U << 16) | (2U << 18);
    GPIOA_PUPDR = (GPIOA_PUPDR & ~((3U << 16) | (3U << 18))) | (1U << 16) | (1U << 18);
    GPIOA_AFRH  = (GPIOA_AFRH  & ~((15U << 0) | (15U << 4))) | (1U << 0)  | (1U << 4);

    /* PB6, PB7 -> AF2 (TIM4_CH1/CH2), 上拉输入 */
    GPIOB_MODER = (GPIOB_MODER & ~((3U << 12) | (3U << 14))) | (2U << 12) | (2U << 14);
    GPIOB_PUPDR = (GPIOB_PUPDR & ~((3U << 12) | (3U << 14))) | (1U << 12) | (1U << 14);
    GPIOB_AFRL  = (GPIOB_AFRL  & ~((15U << 24) | (15U << 28))) | (2U << 24) | (2U << 28);

    /* TIM1 正交编码器模式 3（TI1 与 TI2 双边沿 4 倍频） */
    TIM1_CR1 = 0U;
    TIM1_ARR = 0xFFFFU;
    TIM1_CCMR1 = (1U << 0) | (1U << 8) | (3U << 4) | (3U << 12);
    TIM1_CCER = 0U;
    TIM1_SMCR = 3U;
    TIM1_CNT = 0U;
    TIM1_CR1 = 1U;

    /* TIM4 正交编码器模式 3（TI1 与 TI2 双边沿 4 倍频） */
    TIM4_CR1 = 0U;
    TIM4_ARR = 0xFFFFU;
    TIM4_CCMR1 = (1U << 0) | (1U << 8) | (3U << 4) | (3U << 12);
    TIM4_CCER = 0U;
    TIM4_SMCR = 3U;
    TIM4_CNT = 0U;
    TIM4_CR1 = 1U;
}

int main(void)
{
    board_init();
    motor_driver_init_safe();
    motor_coast();
    encoder_init();

    board_log_text("ENCODER_READ_TEST ready (motors coast); spin left/right wheels by hand!\r\n");

    int32_t left_total = 0;
    int32_t right_total = 0;
    uint16_t prev_l = (uint16_t)TIM1_CNT;
    uint16_t prev_r = (uint16_t)TIM4_CNT;

    while (1) {
        const uint32_t now = board_millis();
        const uint16_t cur_l = (uint16_t)TIM1_CNT;
        const uint16_t cur_r = (uint16_t)TIM4_CNT;
        const int16_t dl = (int16_t)(cur_l - prev_l);
        const int16_t dr = (int16_t)(cur_r - prev_r);
        prev_l = cur_l;
        prev_r = cur_r;
        left_total += dl;
        right_total += dr;

        board_log_text("ENC left=");
        board_log_i32(left_total);
        board_log_text(" (dL=");
        board_log_i32(dl);
        board_log_text(") right=");
        board_log_i32(right_total);
        board_log_text(" (dR=");
        board_log_i32(dr);
        board_log_text(")\r\n");

        while ((uint32_t)(board_millis() - now) < 200U) {
        }
    }
}

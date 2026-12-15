#include "motor_driver.h"

#include "config.h"

#include <stdint.h>

#define REG32(addr) (*(volatile uint32_t *)(uintptr_t)(addr))

#define RCC_AHB1ENR REG32(0x40023830U)
#define RCC_APB1ENR REG32(0x40023840U)

#define GPIOB_MODER REG32(0x40020400U)
#define GPIOB_OTYPER REG32(0x40020404U)
#define GPIOB_OSPEEDR REG32(0x40020408U)
#define GPIOB_PUPDR REG32(0x4002040CU)
#define GPIOB_BSRR REG32(0x40020418U)
#define GPIOB_AFRL REG32(0x40020420U)
#define GPIOB_AFRH REG32(0x40020424U)

/* 中文注释：TIM2 用于正转慢衰减（PB3=TIM2_CH2/AF1，PB10=TIM2_CH3/AF1）。 */
#define TIM2_CR1 REG32(0x40000000U)
#define TIM2_EGR REG32(0x40000014U)
#define TIM2_CCMR1 REG32(0x40000018U)
#define TIM2_CCMR2 REG32(0x4000001CU)
#define TIM2_CCER REG32(0x40000020U)
#define TIM2_CNT REG32(0x40000024U)
#define TIM2_PSC REG32(0x40000028U)
#define TIM2_ARR REG32(0x4000002CU)
#define TIM2_CCR2 REG32(0x40000038U)
#define TIM2_CCR3 REG32(0x4000003CU)

/* 中文注释：TIM3 用于反转慢衰减（PB4=TIM3_CH1/AF2，PB5=TIM3_CH2/AF2）。 */
#define TIM3_CR1 REG32(0x40000400U)
#define TIM3_EGR REG32(0x40000414U)
#define TIM3_CCMR1 REG32(0x40000418U)
#define TIM3_CCER REG32(0x40000420U)
#define TIM3_CNT REG32(0x40000424U)
#define TIM3_PSC REG32(0x40000428U)
#define TIM3_ARR REG32(0x4000042CU)
#define TIM3_CCR1 REG32(0x40000434U)
#define TIM3_CCR2 REG32(0x40000438U)

#define MOTOR_A_IN1 (1U << 3)
#define MOTOR_A_IN2 (1U << 5)
#define MOTOR_B_IN1 (1U << 4)
#define MOTOR_B_IN2 (1U << 10)
#define MOTOR_INPUT_MASK (MOTOR_A_IN1 | MOTOR_A_IN2 | MOTOR_B_IN1 | MOTOR_B_IN2)

static void gpio_set_output_modes(void)
{
    const uint32_t pin_mask =
        (3U << 6) | (3U << 8) | (3U << 10) | (3U << 20);

    GPIOB_MODER = (GPIOB_MODER & ~pin_mask) |
                  (1U << 6) | (1U << 8) | (1U << 10) | (1U << 20);
}

void motor_driver_init_safe(void)
{
    const uint32_t pin_mask =
        (3U << 6) | (3U << 8) | (3U << 10) | (3U << 20);

    RCC_AHB1ENR |= (1U << 1);
    RCC_APB1ENR |= (1U << 0) | (1U << 1);
    (void)RCC_APB1ENR;

    /* 中文注释：程序接管后先将四路控制脚锁存为低，再配置 GPIO 与 TIM2/TIM3。 */
    GPIOB_BSRR = MOTOR_INPUT_MASK << 16;
    GPIOB_PUPDR = (GPIOB_PUPDR & ~pin_mask) |
                  (2U << 6) | (2U << 8) | (2U << 10) | (2U << 20);
    GPIOB_OTYPER &= ~MOTOR_INPUT_MASK;
    GPIOB_OSPEEDR &= ~pin_mask;
    /* 中文注释：预配置 AF：PB3=AF1(TIM2), PB4=AF2(TIM3), PB5=AF2(TIM3), PB10=AF1(TIM2)。 */
    GPIOB_AFRL = (GPIOB_AFRL & ~((15U << 12) | (15U << 16) | (15U << 20))) |
                 (1U << 12) | (2U << 16) | (2U << 20);
    GPIOB_AFRH = (GPIOB_AFRH & ~(15U << 8)) | (1U << 8);
    gpio_set_output_modes();

    /* 中文注释：TIM2 与 TIM3 均配置为 10kHz（16MHz / 1600），PWM1 输出反相刹车占空比。 */
    TIM2_CR1 = 0U;
    TIM2_CCER = 0U;
    TIM2_PSC = 0U;
    TIM2_ARR = MOTOR_PWM_TIMER_ARR;
    TIM2_CCR2 = 0U;
    TIM2_CCR3 = 0U;
    TIM2_CCMR1 = (6U << 12) | (1U << 11);
    TIM2_CCMR2 = (6U << 4) | (1U << 3);
    TIM2_EGR = 1U;
    TIM2_CNT = 0U;
    TIM2_CR1 = (1U << 7) | (1U << 0);

    TIM3_CR1 = 0U;
    TIM3_CCER = 0U;
    TIM3_PSC = 0U;
    TIM3_ARR = MOTOR_PWM_TIMER_ARR;
    TIM3_CCR1 = 0U;
    TIM3_CCR2 = 0U;
    TIM3_CCMR1 = (6U << 4) | (1U << 3) | (6U << 12) | (1U << 11);
    TIM3_EGR = 1U;
    TIM3_CNT = 0U;
    TIM3_CR1 = (1U << 7) | (1U << 0);

    motor_coast();
}

static uint16_t duty_to_slow_decay_compare(uint16_t duty_permille)
{
    if (duty_permille > 1000U) duty_permille = 1000U;
    const uint32_t brake_permille = 1000U - duty_permille;
    return (uint16_t)(((MOTOR_PWM_TIMER_ARR + 1U) * brake_permille) / 1000U);
}

static int16_t clamp_motor_input(int16_t value)
{
    if (value < -(int16_t)MOTOR_MAX_REVERSE_PERMILLE) {
        return (int16_t)(-(int16_t)MOTOR_MAX_REVERSE_PERMILLE);
    }
    if (value > (int16_t)MOTOR_MAX_DUTY_PERMILLE) {
        return (int16_t)MOTOR_MAX_DUTY_PERMILLE;
    }
    return value;
}

void motor_drive_signed(int16_t *left_permille, int16_t *right_permille)
{
    int16_t left = clamp_motor_input(*left_permille);
    int16_t right = clamp_motor_input(*right_permille);

    if (MOTOR_RIGHT_COMPENSATION_TENTHS_PERCENT != 0 && right != 0) {
        const int32_t factor = 1000 + (int32_t)MOTOR_RIGHT_COMPENSATION_TENTHS_PERCENT;
        int32_t scaled = ((int32_t)right * factor + ((right > 0) ? 500 : -500)) / 1000;
        if (scaled > (int32_t)MOTOR_MAX_DUTY_PERMILLE) {
            scaled = (int32_t)MOTOR_MAX_DUTY_PERMILLE;
        } else if (scaled < -(int32_t)MOTOR_MAX_REVERSE_PERMILLE) {
            scaled = -(int32_t)MOTOR_MAX_REVERSE_PERMILLE;
        }
        right = (int16_t)scaled;
    }

    *left_permille = left;
    *right_permille = right;

    if (left == 0 && right == 0) {
        motor_coast();
        return;
    }

    uint32_t moder = GPIOB_MODER & ~((3U << 6) | (3U << 8) | (3U << 10) | (3U << 20));
    uint32_t tim2_ccer = 0U;
    uint32_t tim3_ccer = 0U;
    uint32_t set_high = 0U;

    /* 中文注释：左轮 MOTOR-B：正转 PB4=1 + PB10(TIM2_CH3) PWM；反转 PB10=1 + PB4(TIM3_CH1) PWM；0 为刹车。 */
    if (left > 0) {
        TIM2_CCR3 = duty_to_slow_decay_compare((uint16_t)left);
        moder |= (1U << 8) | (2U << 20);
        tim2_ccer |= (1U << 8);
        set_high |= MOTOR_B_IN1;
    } else if (left < 0) {
        TIM3_CCR1 = duty_to_slow_decay_compare((uint16_t)(-left));
        moder |= (2U << 8) | (1U << 20);
        tim3_ccer |= (1U << 0);
        set_high |= MOTOR_B_IN2;
    } else {
        moder |= (1U << 8) | (1U << 20);
        set_high |= MOTOR_B_IN1 | MOTOR_B_IN2;
    }

    /* 中文注释：右轮 MOTOR-A：正转 PB5=1 + PB3(TIM2_CH2) PWM；反转 PB3=1 + PB5(TIM3_CH2) PWM；0 为刹车。 */
    if (right > 0) {
        TIM2_CCR2 = duty_to_slow_decay_compare((uint16_t)right);
        moder |= (2U << 6) | (1U << 10);
        tim2_ccer |= (1U << 4);
        set_high |= MOTOR_A_IN2;
    } else if (right < 0) {
        TIM3_CCR2 = duty_to_slow_decay_compare((uint16_t)(-right));
        moder |= (1U << 6) | (2U << 10);
        tim3_ccer |= (1U << 4);
        set_high |= MOTOR_A_IN1;
    } else {
        moder |= (1U << 6) | (1U << 10);
        set_high |= MOTOR_A_IN1 | MOTOR_A_IN2;
    }

    GPIOB_BSRR = set_high;
    GPIOB_MODER = moder;
    TIM2_CCER = tim2_ccer;
    TIM3_CCER = tim3_ccer;
}

void motor_coast(void)
{
    /* 中文注释：停止时关闭 TIM2/TIM3 输出并四路切回 GPIO 低电平，AT8236 进入休眠。 */
    TIM2_CCER = 0U;
    TIM3_CCER = 0U;
    TIM2_CCR2 = 0U;
    TIM2_CCR3 = 0U;
    TIM3_CCR1 = 0U;
    TIM3_CCR2 = 0U;
    gpio_set_output_modes();
    GPIOB_BSRR = MOTOR_INPUT_MASK << 16;
}

void motor_brake_hold(void)
{
    /* 中文注释：AT8236 双高硬急刹，但不关闭 TIM2/TIM3 计数器，刹停后可无缝恢复 PWM 转向。 */
    TIM2_CCER = 0U;
    TIM3_CCER = 0U;
    GPIOB_BSRR = MOTOR_INPUT_MASK;
    gpio_set_output_modes();
}

void motor_brake_latched(void)
{
    /* 中文注释：AT8236 资料中双输入同时为高表示刹车；终点确认后保持此态锁定。 */
    TIM2_CR1 &= ~1U;
    TIM3_CR1 &= ~1U;
    TIM2_CCER = 0U;
    TIM3_CCER = 0U;
    GPIOB_BSRR = MOTOR_INPUT_MASK;
    gpio_set_output_modes();
}

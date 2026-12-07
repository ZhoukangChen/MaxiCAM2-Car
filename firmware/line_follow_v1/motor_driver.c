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
    const uint32_t af_mask = (15U << 16) | (15U << 20);

    RCC_AHB1ENR |= (1U << 1);
    RCC_APB1ENR |= (1U << 1);
    (void)RCC_APB1ENR;

    /* 中文注释：程序接管后先将四路控制脚锁存为低，再配置 GPIO 和 PWM。 */
    GPIOB_BSRR = MOTOR_INPUT_MASK << 16;
    GPIOB_PUPDR = (GPIOB_PUPDR & ~pin_mask) |
                  (2U << 6) | (2U << 8) | (2U << 10) | (2U << 20);
    GPIOB_OTYPER &= ~MOTOR_INPUT_MASK;
    GPIOB_OSPEEDR &= ~pin_mask;
    gpio_set_output_modes();

    /* 中文注释：先以零占空比配置 TIM3，再启用 PB4/PB5 的 CH1/CH2 PWM。 */
    TIM3_CR1 = 0U;
    TIM3_CCER = 0U;
    TIM3_PSC = 0U;
    TIM3_ARR = MOTOR_PWM_TIMER_ARR;
    TIM3_CCR1 = 0U;
    TIM3_CCR2 = 0U;
    TIM3_CCMR1 = (6U << 4) | (1U << 3) | (6U << 12) | (1U << 11);
    TIM3_EGR = 1U;
    TIM3_CNT = 0U;

    /* 中文注释：AF2 将 PB4 接 TIM3_CH1、PB5 接 TIM3_CH2；另两脚保持低电平。 */
    GPIOB_AFRL = (GPIOB_AFRL & ~af_mask) | (2U << 16) | (2U << 20);
    GPIOB_MODER = (GPIOB_MODER & ~pin_mask) |
                  (1U << 6) | (2U << 8) | (2U << 10) | (1U << 20);
    TIM3_CCER = (1U << 0) | (1U << 4);
    TIM3_CR1 = (1U << 7) | (1U << 0);

    motor_coast();
}

static uint16_t duty_to_compare(uint16_t duty_permille)
{
    if (duty_permille > 1000U) duty_permille = 1000U;
    return (uint16_t)(((MOTOR_PWM_TIMER_ARR + 1U) * duty_permille) / 1000U);
}

void motor_drive_forward(uint16_t *left_permille, uint16_t *right_permille)
{
    uint16_t left = *left_permille;
    uint16_t right = *right_permille;

    if (left > MOTOR_MAX_DUTY_PERMILLE) {
        left = MOTOR_MAX_DUTY_PERMILLE;
    }
    if (right > MOTOR_MAX_DUTY_PERMILLE) {
        right = MOTOR_MAX_DUTY_PERMILLE;
    }

    /* 中文注释：右轮 MOTOR-A 按估计补偿 2.9%，四舍五入并限制在 1000‰。 */
    right = (uint16_t)(((uint32_t)right *
                        (1000U + MOTOR_RIGHT_COMPENSATION_TENTHS_PERCENT) +
                        500U) / 1000U);
    if (right > MOTOR_MAX_DUTY_PERMILLE) {
        right = MOTOR_MAX_DUTY_PERMILLE;
    }
    *left_permille = left;
    *right_permille = right;

    /* 中文注释：右轮 AIN2/PB5、左轮 BIN1/PB4 使用 PWM；AIN1/PB3、BIN2/PB10 拉低。 */
    GPIOB_BSRR = (MOTOR_A_IN1 | MOTOR_B_IN2) << 16;
    TIM3_CCR1 = duty_to_compare(left);
    TIM3_CCR2 = duty_to_compare(right);
}

void motor_coast(void)
{
    /* 中文注释：两路输入全低是滑行，不是主动刹车。 */
    GPIOB_BSRR = (MOTOR_A_IN1 | MOTOR_B_IN2) << 16;
    TIM3_CCR1 = 0U;
    TIM3_CCR2 = 0U;
}

void motor_brake_latched(void)
{
    /* 中文注释：AT8236 资料中双输入同时为高表示刹车；结束后保持此态锁定。 */
    TIM3_CR1 &= ~1U;
    TIM3_CCER = 0U;
    GPIOB_BSRR = MOTOR_INPUT_MASK;
    gpio_set_output_modes();
}

#include <stdint.h>

/* 中文注释：NUCLEO-F446RE 复位后使用默认 16 MHz HSI。 */
#define REG32(addr) (*(volatile uint32_t *)(uintptr_t)(addr))

#define RCC_AHB1ENR REG32(0x40023830U)
#define RCC_APB1ENR REG32(0x40023840U)

#define GPIOA_MODER REG32(0x40020000U)
#define GPIOA_AFRL REG32(0x40020020U)
#define GPIOB_MODER REG32(0x40020400U)
#define GPIOB_OTYPER REG32(0x40020404U)
#define GPIOB_OSPEEDR REG32(0x40020408U)
#define GPIOB_PUPDR REG32(0x4002040CU)
#define GPIOB_BSRR REG32(0x40020418U)
#define GPIOB_AFRL REG32(0x40020420U)
#define GPIOB_AFRH REG32(0x40020424U)

/* 中文注释：TIM2 用于 PB3(TIM2_CH2/AIN1) 与 PB10(TIM2_CH3/BIN2) 的慢衰减反相 PWM。 */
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

#define USART2_SR REG32(0x40004400U)
#define USART2_DR REG32(0x40004404U)
#define USART2_BRR REG32(0x40004408U)
#define USART2_CR1 REG32(0x4000440CU)
#define USART2_CR2 REG32(0x40004410U)
#define USART2_CR3 REG32(0x40004414U)

#define SYST_CSR REG32(0xE000E010U)
#define SYST_RVR REG32(0xE000E014U)
#define SYST_CVR REG32(0xE000E018U)

#define USART_SR_TXE (1U << 7)
#define USART_SR_RXNE (1U << 5)
#define USART_CR1_UE (1U << 13)
#define USART_CR1_TE (1U << 3)
#define USART_CR1_RE (1U << 2)

/*
 * 中文注释：AT8236 接线与慢衰减（驱动<->刹车）映射：
 * - 右轮 MOTOR-A 前进：AIN2/PB5=1，AIN1/PB3(TIM2_CH2) 输出反相 PWM（低=驱动，高=刹车）
 * - 左轮 MOTOR-B 前进：BIN1/PB4=1，BIN2/PB10(TIM2_CH3) 输出反相 PWM（低=驱动，高=刹车）
 * - 停止时四路全部拉低（0,0），让 AT8236 进入休眠/滑行停止。
 */
#define MOTOR_A_IN1 (1U << 3)
#define MOTOR_A_IN2 (1U << 5)
#define MOTOR_B_IN1 (1U << 4)
#define MOTOR_B_IN2 (1U << 10)
#define MOTOR_INPUT_MASK (MOTOR_A_IN1 | MOTOR_A_IN2 | MOTOR_B_IN1 | MOTOR_B_IN2)

#define COMMAND_BUFFER_SIZE 32U
#define ARM_WINDOW_MS 5000U
#define TEST_PWM_TIMER_ARR 1599U
#define TEST_DURATION_MS 1000U
#define MAX_DUTY_PERMILLE 1000U
#define READY_REPEAT_MS 1000U

static volatile uint32_t g_milliseconds;
static uint8_t g_armed;
static uint32_t g_arm_deadline;
static char g_command[COMMAND_BUFFER_SIZE];
static uint8_t g_command_length;
static uint8_t g_discard_line;
static uint32_t g_last_ready_ms;

void SysTick_Handler(void)
{
    g_milliseconds++;
}

static void delay_ms(uint32_t duration_ms)
{
    const uint32_t start = g_milliseconds;
    while ((uint32_t)(g_milliseconds - start) < duration_ms) {
        __asm volatile("wfi");
    }
}

static void motor_set_all_gpio_low(void)
{
    const uint32_t pin_mask =
        (3U << 6) | (3U << 8) | (3U << 10) | (3U << 20);
    const uint32_t out_bits =
        (1U << 6) | (1U << 8) | (1U << 10) | (1U << 20);

    GPIOB_BSRR = MOTOR_INPUT_MASK << 16;
    GPIOB_MODER = (GPIOB_MODER & ~pin_mask) | out_bits;
    GPIOB_BSRR = MOTOR_INPUT_MASK << 16;
}

static void motor_outputs_off(void)
{
    /* 中文注释：先拉低前进方向脚，再关闭 TIM2 输出并把四路切回 GPIO 低电平。 */
    GPIOB_BSRR = (MOTOR_A_IN2 | MOTOR_B_IN1) << 16;
    TIM2_CCER = 0U;
    TIM2_CCR2 = 0U;
    TIM2_CCR3 = 0U;
    motor_set_all_gpio_low();
}

static void motor_gpio_init_safe(void)
{
    const uint32_t pin_mask =
        (3U << 6) | (3U << 8) | (3U << 10) | (3U << 20);
    const uint32_t pulldown_bits =
        (2U << 6) | (2U << 8) | (2U << 10) | (2U << 20);

    RCC_AHB1ENR |= 1U << 1;
    (void)RCC_AHB1ENR;
    GPIOB_BSRR = MOTOR_INPUT_MASK << 16;
    GPIOB_PUPDR = (GPIOB_PUPDR & ~pin_mask) | pulldown_bits;
    GPIOB_OTYPER &= ~MOTOR_INPUT_MASK;
    GPIOB_OSPEEDR &= ~pin_mask;
    /* 中文注释：预先把 PB3 和 PB10 的 AF 配置为 AF1(TIM2)，平时保持普通 GPIO 低电平。 */
    GPIOB_AFRL = (GPIOB_AFRL & ~(15U << 12)) | (1U << 12);
    GPIOB_AFRH = (GPIOB_AFRH & ~(15U << 8)) | (1U << 8);
    motor_set_all_gpio_low();
}

static void motor_pwm_init(void)
{
    RCC_APB1ENR |= 1U << 0;
    (void)RCC_APB1ENR;
    TIM2_CR1 = 0U;
    TIM2_CCER = 0U;
    TIM2_PSC = 0U;
    TIM2_ARR = TEST_PWM_TIMER_ARR;
    TIM2_CCR2 = 0U;
    TIM2_CCR3 = 0U;
    /* 中文注释：CH2(PB3) 与 CH3(PB10) 均为 PWM1 模式（CNT<CCR 输出高=刹车，CNT>=CCR 输出低=驱动）。 */
    TIM2_CCMR1 = (6U << 12) | (1U << 11);
    TIM2_CCMR2 = (6U << 4) | (1U << 3);
    TIM2_EGR = 1U;
    TIM2_CNT = 0U;
    TIM2_CR1 = (1U << 7) | (1U << 0);
    motor_outputs_off();
}

static void uart2_init(void)
{
    /* 中文注释：日志/命令走 ST-LINK 虚拟串口 USART2：PA2 TX、PA3 RX。 */
    RCC_AHB1ENR |= 1U << 0;
    RCC_APB1ENR |= 1U << 17;
    (void)RCC_APB1ENR;
    GPIOA_MODER &= ~((3U << 4) | (3U << 6));
    GPIOA_MODER |= (2U << 4) | (2U << 6);
    GPIOA_AFRL &= ~((15U << 8) | (15U << 12));
    GPIOA_AFRL |= (7U << 8) | (7U << 12);
    USART2_CR1 = 0U;
    USART2_CR2 = 0U;
    USART2_CR3 = 0U;
    USART2_BRR = 139U;
    USART2_CR1 = USART_CR1_UE | USART_CR1_TE | USART_CR1_RE;
}

static void systick_init(void)
{
    /* 中文注释：16 MHz HSI 下每 1 ms 递增一次，限制单轮动作时长。 */
    SYST_CSR = 0U;
    SYST_RVR = 16000U - 1U;
    SYST_CVR = 0U;
    SYST_CSR = 7U;
}

static void uart2_write_byte(uint8_t value)
{
    while ((USART2_SR & USART_SR_TXE) == 0U) {
    }
    USART2_DR = value;
}

static void uart2_write_text(const char *text)
{
    while (*text != '\0') uart2_write_byte((uint8_t)*text++);
}

static uint8_t text_equals(const char *left, const char *right)
{
    while (*left != '\0' && *right != '\0') {
        if (*left != *right) return 0U;
        left++;
        right++;
    }
    return (*left == '\0' && *right == '\0') ? 1U : 0U;
}

static uint8_t parse_duty(const char *text, uint16_t *duty)
{
    uint32_t value = 0U;
    if (*text == '\0') return 0U;
    while (*text != '\0') {
        if (*text < '0' || *text > '9') return 0U;
        value = value * 10U + (uint32_t)(*text - '0');
        if (value > MAX_DUTY_PERMILLE) return 0U;
        text++;
    }
    if (value == 0U) return 0U;
    *duty = (uint16_t)value;
    return 1U;
}

static uint8_t parse_motor_command(const char *command, uint8_t *motor_b,
                                   uint16_t *duty)
{
    const char *digits = 0;
    if (command[0] == 'L' && command[1] == 'E' && command[2] == 'F' &&
        command[3] == 'T' && command[4] == ' ') {
        *motor_b = 1U;
        digits = command + 5;
    } else if (command[0] == 'R' && command[1] == 'I' && command[2] == 'G' &&
               command[3] == 'H' && command[4] == 'T' && command[5] == ' ') {
        *motor_b = 0U;
        digits = command + 6;
    } else {
        return 0U;
    }
    return parse_duty(digits, duty);
}

static uint16_t duty_to_slow_decay_compare(uint16_t duty_permille)
{
    /* 中文注释：反相占空比：duty 越大，低电平（驱动）时间越长，高电平（刹车）时间越短。 */
    const uint32_t brake_permille = MAX_DUTY_PERMILLE - duty_permille;
    return (uint16_t)(((TEST_PWM_TIMER_ARR + 1U) * brake_permille) / 1000U);
}

static void run_one_motor_slow_decay(uint8_t motor_b, uint16_t duty)
{
    const uint16_t brake_compare = duty_to_slow_decay_compare(duty);

    motor_outputs_off();
    if (motor_b != 0U) {
        /* 中文注释：左轮 MOTOR-B：BIN1/PB4=1，BIN2/PB10(TIM2_CH3) 输出反相 10kHz PWM。 */
        TIM2_CCR3 = brake_compare;
        TIM2_EGR = 1U;
        GPIOB_MODER = (GPIOB_MODER & ~(3U << 20)) | (2U << 20);
        TIM2_CCER = 1U << 8;
        GPIOB_BSRR = MOTOR_B_IN1;
    } else {
        /* 中文注释：右轮 MOTOR-A：AIN2/PB5=1，AIN1/PB3(TIM2_CH2) 输出反相 10kHz PWM。 */
        TIM2_CCR2 = brake_compare;
        TIM2_EGR = 1U;
        GPIOB_MODER = (GPIOB_MODER & ~(3U << 6)) | (2U << 6);
        TIM2_CCER = 1U << 4;
        GPIOB_BSRR = MOTOR_A_IN2;
    }
    delay_ms(TEST_DURATION_MS);
    motor_outputs_off();
}

static void handle_command(const char *command)
{
    uint8_t motor_b = 0U;
    uint16_t duty = 0U;

    if (text_equals(command, "ARM") != 0U) {
        motor_outputs_off();
        g_armed = 1U;
        g_arm_deadline = g_milliseconds + ARM_WINDOW_MS;
        uart2_write_text("ARMED 5s; slow_decay 10kHz; send LEFT or RIGHT and PWM\r\n");
        return;
    }

    if (g_armed != 0U && (int32_t)(g_milliseconds - g_arm_deadline) < 0) {
        g_armed = 0U;
        if (parse_motor_command(command, &motor_b, &duty) == 0U) {
            motor_outputs_off();
            uart2_write_text("REJECTED; use LEFT/RIGHT 1..1000; outputs low\r\n");
            return;
        }

        uart2_write_text(motor_b != 0U ? "SLOW_DECAY_START motor=LEFT" :
                                         "SLOW_DECAY_START motor=RIGHT");
        uart2_write_text(" pwm=");
        {
            char digits[5];
            uint32_t value = duty;
            uint8_t count = 0U;
            do {
                digits[count++] = (char)('0' + (value % 10U));
                value /= 10U;
            } while (value != 0U && count < (uint8_t)sizeof(digits));
            while (count > 0U) uart2_write_byte((uint8_t)digits[--count]);
        }
        uart2_write_text("permille duration=1000ms\r\n");
        run_one_motor_slow_decay(motor_b, duty);
        uart2_write_text(motor_b != 0U ?
                         "SLOW_DECAY_DONE motor=LEFT outputs=low\r\n" :
                         "SLOW_DECAY_DONE motor=RIGHT outputs=low\r\n");
        return;
    }

    g_armed = 0U;
    motor_outputs_off();
    uart2_write_text("IGNORED; send ARM first; outputs low\r\n");
}

static void uart2_process_input(void)
{
    if ((USART2_SR & USART_SR_RXNE) == 0U) return;

    const char character = (char)(USART2_DR & 0xFFU);
    if (character == '\r') return;
    if (character == '\n') {
        if (g_discard_line == 0U) {
            g_command[g_command_length] = '\0';
            if (g_command_length > 0U) handle_command(g_command);
        }
        g_command_length = 0U;
        g_discard_line = 0U;
        return;
    }
    if (g_discard_line != 0U) return;
    if (g_command_length >= (COMMAND_BUFFER_SIZE - 1U)) {
        g_command_length = 0U;
        g_discard_line = 1U;
        g_armed = 0U;
        motor_outputs_off();
        uart2_write_text("LINE_TOO_LONG; outputs low\r\n");
        return;
    }
    g_command[g_command_length++] = character;
}

int main(void)
{
    motor_gpio_init_safe();
    systick_init();
    uart2_init();
    motor_pwm_init();
    uart2_write_text("MOTOR_SLOW_DECAY_TEST_READY; 10kHz slow_decay; outputs low; pwm=1..1000; duration=1000ms\r\n");

    for (;;) {
        if (g_armed != 0U && (int32_t)(g_milliseconds - g_arm_deadline) >= 0) {
            g_armed = 0U;
            motor_outputs_off();
            uart2_write_text("ARM_TIMEOUT; outputs low\r\n");
        }
        if (g_armed == 0U &&
            (uint32_t)(g_milliseconds - g_last_ready_ms) >= READY_REPEAT_MS) {
            g_last_ready_ms = g_milliseconds;
            uart2_write_text("MOTOR_SLOW_DECAY_TEST_READY; 10kHz slow_decay; outputs low; pwm=1..1000; duration=1000ms\r\n");
        }
        uart2_process_input();
    }
}

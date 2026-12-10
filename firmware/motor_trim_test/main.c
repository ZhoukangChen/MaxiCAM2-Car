#include <stdint.h>

/* 中文注释：复位后使用 NUCLEO-F446RE 默认的 16 MHz HSI 时钟。 */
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

#define TIM3_CR1 REG32(0x40000400U)
#define TIM3_EGR REG32(0x40000414U)
#define TIM3_CCMR1 REG32(0x40000418U)
#define TIM3_CCER REG32(0x40000420U)
#define TIM3_CNT REG32(0x40000424U)
#define TIM3_PSC REG32(0x40000428U)
#define TIM3_ARR REG32(0x4000042CU)
#define TIM3_CCR1 REG32(0x40000434U)
#define TIM3_CCR2 REG32(0x40000438U)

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

/* 中文注释：右轮 MOTOR-A 用 AIN2/PB5，左轮 MOTOR-B 用 BIN1/PB4。 */
#define MOTOR_A_IN1 (1U << 3)
#define MOTOR_A_IN2 (1U << 5)
#define MOTOR_B_IN1 (1U << 4)
#define MOTOR_B_IN2 (1U << 10)
#define MOTOR_INPUT_MASK (MOTOR_A_IN1 | MOTOR_A_IN2 | MOTOR_B_IN1 | MOTOR_B_IN2)

#define COMMAND_BUFFER_SIZE 16U
#define ARM_WINDOW_MS 5000U
#define TEST_PWM_TIMER_ARR 1599U
#define BASE_DUTY_PERMILLE 750U
#define MAX_RIGHT_COMP_PERCENT 33U
#define TEST_DURATION_MS 3000U
#define READY_REPEAT_MS 1000U

static volatile uint32_t g_milliseconds;
static uint8_t g_armed;
static uint32_t g_arm_deadline;
static char g_command[COMMAND_BUFFER_SIZE];
static uint8_t g_command_length;
static uint8_t g_discard_line;
static uint32_t g_last_ready_ms;
static uint8_t g_right_comp_percent;
static uint16_t g_right_duty_permille = BASE_DUTY_PERMILLE;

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

static void motor_inputs_safe_low(void)
{
    const uint32_t pins[] = {3U, 5U, 4U, 10U};
    uint32_t config_mask = 0U;
    uint32_t pulldown_bits = 0U;
    uint32_t output_mode_bits = 0U;

    /* 中文注释：先将 AT8236 四路逻辑输入锁存为低，再配置 GPIO 输出模式。 */
    RCC_AHB1ENR |= 1U << 1;
    (void)RCC_AHB1ENR;
    GPIOB_BSRR = MOTOR_INPUT_MASK << 16;

    for (uint32_t i = 0U; i < (uint32_t)(sizeof(pins) / sizeof(pins[0])); i++) {
        const uint32_t shift = pins[i] * 2U;
        config_mask |= 3U << shift;
        pulldown_bits |= 2U << shift;
        output_mode_bits |= 1U << shift;
    }

    GPIOB_PUPDR = (GPIOB_PUPDR & ~config_mask) | pulldown_bits;
    GPIOB_OTYPER &= ~MOTOR_INPUT_MASK;
    GPIOB_OSPEEDR &= ~config_mask;
    GPIOB_MODER = (GPIOB_MODER & ~config_mask) | output_mode_bits;
    GPIOB_BSRR = MOTOR_INPUT_MASK << 16;
}

static void motor_outputs_off(void)
{
    /* 中文注释：PWM 归零、方向输入拉低；测试结束时两路均回到滑行停止。 */
    TIM3_CCR1 = 0U;
    TIM3_CCR2 = 0U;
    GPIOB_BSRR = MOTOR_INPUT_MASK << 16;
}

static void motor_pwm_init(void)
{
    const uint32_t pwm_pin_mask = (3U << 8) | (3U << 10);
    const uint32_t pwm_af_mask = (15U << 16) | (15U << 20);

    RCC_APB1ENR |= 1U << 1;
    (void)RCC_APB1ENR;
    TIM3_CR1 = 0U;
    TIM3_CCER = 0U;
    TIM3_PSC = 0U;
    TIM3_ARR = TEST_PWM_TIMER_ARR;
    TIM3_CCR1 = 0U;
    TIM3_CCR2 = 0U;
    TIM3_CCMR1 = (6U << 4) | (1U << 3) | (6U << 12) | (1U << 11);
    TIM3_EGR = 1U;
    TIM3_CNT = 0U;

    /* 中文注释：D5/PB4=左轮 TIM3_CH1，D4/PB5=右轮 TIM3_CH2，均为 AF2。 */
    GPIOB_AFRL = (GPIOB_AFRL & ~pwm_af_mask) | (2U << 16) | (2U << 20);
    GPIOB_MODER = (GPIOB_MODER & ~pwm_pin_mask) | (2U << 8) | (2U << 10);
    TIM3_CCER = (1U << 0) | (1U << 4);
    TIM3_CR1 = (1U << 7) | (1U << 0);
    motor_outputs_off();
}

static void uart2_init(void)
{
    /* 中文注释：NUCLEO 默认把 USART2 PA2/PA3 接到 ST-LINK 虚拟串口。 */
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
    /* 中文注释：16 MHz HSI 下配置 1 ms 节拍，限制电机脉冲时长。 */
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

static void uart2_write_uint(uint32_t value)
{
    char digits[10];
    uint32_t length = 0U;

    if (value == 0U) {
        uart2_write_byte((uint8_t)'0');
        return;
    }
    while (value > 0U && length < (uint32_t)sizeof(digits)) {
        digits[length++] = (char)('0' + (value % 10U));
        value /= 10U;
    }
    while (length > 0U) uart2_write_byte((uint8_t)digits[--length]);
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

static uint8_t parse_compensation(const char *command, uint8_t *percent)
{
    const char *cursor = command;
    uint32_t value = 0U;

    /* 中文注释：串口内部命令格式为 C0..C33；拒绝符号、空值和越界值。 */
    if (*cursor++ != 'C' || *cursor == '\0') return 0U;
    while (*cursor != '\0') {
        if (*cursor < '0' || *cursor > '9') return 0U;
        value = value * 10U + (uint32_t)(*cursor - '0');
        if (value > MAX_RIGHT_COMP_PERCENT) return 0U;
        cursor++;
    }

    *percent = (uint8_t)value;
    return 1U;
}

static void run_straight_pulse(void)
{
    const uint16_t left_compare = (uint16_t)(
        ((TEST_PWM_TIMER_ARR + 1U) * BASE_DUTY_PERMILLE) / 1000U);
    const uint16_t right_compare = (uint16_t)(
        ((TEST_PWM_TIMER_ARR + 1U) * g_right_duty_permille) / 1000U);

    motor_outputs_off();
    /* 中文注释：左轮 MOTOR-B 保持 750‰，右轮 MOTOR-A 使用经验证的补偿 PWM。 */
    GPIOB_BSRR = (MOTOR_A_IN1 | MOTOR_B_IN2) << 16;
    TIM3_CCR1 = left_compare;
    TIM3_CCR2 = right_compare;
    delay_ms(TEST_DURATION_MS);
    motor_outputs_off();
}

static void handle_command(const char *command)
{
    uint8_t compensation_percent = 0U;

    if (g_armed == 0U && parse_compensation(command, &compensation_percent) != 0U) {
        g_right_comp_percent = compensation_percent;
        g_right_duty_permille = (uint16_t)(
            (BASE_DUTY_PERMILLE * (100U + compensation_percent) + 50U) / 100U);
        uart2_write_text("COMP_OK percent=");
        uart2_write_uint(g_right_comp_percent);
        uart2_write_text(" L=750permille R=");
        uart2_write_uint(g_right_duty_permille);
        uart2_write_text(" duration=3000ms\r\n");
        return;
    }

    if (command[0] == 'C') {
        motor_outputs_off();
        uart2_write_text("COMP_REJECT; allowed=0..33%; outputs low\r\n");
        return;
    }

    if (text_equals(command, "ARM") != 0U) {
        g_armed = 1U;
        g_arm_deadline = g_milliseconds + ARM_WINDOW_MS;
        uart2_write_text("ARMED 5s; send S; L=750permille R=");
        uart2_write_uint(g_right_duty_permille);
        uart2_write_text(" duration=3000ms\r\n");
        return;
    }

    if (g_armed != 0U && (int32_t)(g_milliseconds - g_arm_deadline) < 0) {
        g_armed = 0U;
        if (text_equals(command, "S") == 0U) {
            motor_outputs_off();
            uart2_write_text("CANCELLED; inputs low\r\n");
            return;
        }

        uart2_write_text("STRAIGHT_START; L=750permille R=");
        uart2_write_uint(g_right_duty_permille);
        uart2_write_text("permille duration=3000ms\r\n");
        run_straight_pulse();
        uart2_write_text("STRAIGHT_DONE; PWM=0 inputs low\r\n");
        return;
    }

    g_armed = 0U;
    uart2_write_text("IGNORED; send ARM first\r\n");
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
        uart2_write_text("LINE_TOO_LONG; inputs low\r\n");
        return;
    }
    g_command[g_command_length++] = character;
}

int main(void)
{
    /* 中文注释：上电先锁定四路低电平；只有 ARM 后的单字母 S 才会短时驱动。 */
    motor_inputs_safe_low();
    systick_init();
    uart2_init();
    motor_pwm_init();
    uart2_write_text("MOTOR_TRIM_TEST_READY; base=750permille; duration=3000ms; compensation=0..33%; outputs low\r\n");

    for (;;) {
        if (g_armed == 0U &&
            (uint32_t)(g_milliseconds - g_last_ready_ms) >= READY_REPEAT_MS) {
            g_last_ready_ms = g_milliseconds;
            uart2_write_text("MOTOR_TRIM_TEST_READY; base=750permille; duration=3000ms; compensation=0..33%; outputs low\r\n");
        }
        if (g_armed != 0U && (int32_t)(g_milliseconds - g_arm_deadline) >= 0) {
            g_armed = 0U;
            motor_outputs_off();
            uart2_write_text("ARM_TIMEOUT; inputs low\r\n");
        }
        uart2_process_input();
    }
}

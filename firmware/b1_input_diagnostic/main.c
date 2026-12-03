#include <stdint.h>

/* 中文注释：NUCLEO-F446RE 复位后使用 16 MHz HSI 时钟。 */
#define REG32(addr) (*(volatile uint32_t *)(uintptr_t)(addr))

#define RCC_AHB1ENR REG32(0x40023830U)
#define RCC_APB1ENR REG32(0x40023840U)

#define GPIOA_MODER REG32(0x40020000U)
#define GPIOA_OTYPER REG32(0x40020004U)
#define GPIOA_OSPEEDR REG32(0x40020008U)
#define GPIOA_PUPDR REG32(0x4002000CU)
#define GPIOA_AFRL REG32(0x40020020U)

#define GPIOB_MODER REG32(0x40020400U)
#define GPIOB_OTYPER REG32(0x40020404U)
#define GPIOB_OSPEEDR REG32(0x40020408U)
#define GPIOB_PUPDR REG32(0x4002040CU)
#define GPIOB_BSRR REG32(0x40020418U)

#define GPIOC_MODER REG32(0x40020800U)
#define GPIOC_PUPDR REG32(0x4002080CU)
#define GPIOC_IDR REG32(0x40020810U)

#define USART2_SR REG32(0x40004400U)
#define USART2_DR REG32(0x40004404U)
#define USART2_BRR REG32(0x40004408U)
#define USART2_CR1 REG32(0x4000440CU)
#define USART2_CR2 REG32(0x40004410U)
#define USART2_CR3 REG32(0x40004414U)

#define SYST_CSR REG32(0xE000E010U)
#define SYST_RVR REG32(0xE000E014U)
#define SYST_CVR REG32(0xE000E018U)

#define MOTOR_INPUT_MASK ((1U << 3) | (1U << 4) | (1U << 5) | (1U << 10))
#define USER_BUTTON_PIN (1U << 13)
#define USART_SR_TXE (1U << 7)
#define USART_CR1_UE (1U << 13)
#define USART_CR1_TE (1U << 3)

static volatile uint32_t g_milliseconds;

void SysTick_Handler(void)
{
    g_milliseconds++;
}

static void systick_init(void)
{
    /* 中文注释：复位后 HSI 为 16 MHz，用 SysTick 产生 1 ms 节拍。 */
    SYST_CSR = 0U;
    SYST_RVR = 16000U - 1U;
    SYST_CVR = 0U;
    SYST_CSR = 7U;
}

static void delay_ms(uint32_t duration_ms)
{
    const uint32_t start = g_milliseconds;
    while ((uint32_t)(g_milliseconds - start) < duration_ms) {
        __asm volatile("wfi");
    }
}

static void motor_inputs_hold_low(void)
{
    const uint32_t pins[] = {3U, 4U, 5U, 10U};
    uint32_t config_mask = 0U;
    uint32_t output_mode_bits = 0U;

    /* 中文注释：先清四个电机控制脚，再设为低速推挽输出，避免启动时跳高。 */
    RCC_AHB1ENR |= (1U << 1);
    (void)RCC_AHB1ENR;
    GPIOB_BSRR = MOTOR_INPUT_MASK << 16;

    for (uint32_t i = 0U; i < (uint32_t)(sizeof(pins) / sizeof(pins[0])); i++) {
        const uint32_t shift = pins[i] * 2U;
        config_mask |= 3U << shift;
        output_mode_bits |= 1U << shift;
    }

    GPIOB_PUPDR &= ~config_mask;
    GPIOB_OTYPER &= ~MOTOR_INPUT_MASK;
    GPIOB_OSPEEDR &= ~config_mask;
    GPIOB_MODER = (GPIOB_MODER & ~config_mask) | output_mode_bits;
    GPIOB_BSRR = MOTOR_INPUT_MASK << 16;
}

static void uart2_init(void)
{
    const uint32_t pin_mask = 3U << 4;
    const uint32_t af_mask = 15U << 8;

    /* 中文注释：USART2 的 PA2 只输出诊断文字到 ST-LINK 虚拟串口。 */
    RCC_AHB1ENR |= (1U << 0);
    RCC_APB1ENR |= (1U << 17);
    (void)RCC_APB1ENR;

    GPIOA_MODER = (GPIOA_MODER & ~pin_mask) | (2U << 4);
    GPIOA_OTYPER &= ~(1U << 2);
    GPIOA_OSPEEDR &= ~pin_mask;
    GPIOA_PUPDR &= ~pin_mask;
    GPIOA_AFRL = (GPIOA_AFRL & ~af_mask) | (7U << 8);

    USART2_CR1 = 0U;
    USART2_CR2 = 0U;
    USART2_CR3 = 0U;
    USART2_BRR = 139U;
    USART2_CR1 = USART_CR1_UE | USART_CR1_TE;
}

static void pc13_input_init(void)
{
    RCC_AHB1ENR |= (1U << 2);
    (void)RCC_AHB1ENR;

    /* 中文注释：PC13 保持输入，只改变内部弱上拉/下拉，不主动驱动该脚。 */
    GPIOC_MODER &= ~(3U << 26);
    GPIOC_PUPDR &= ~(3U << 26);
}

static void pc13_set_pull(uint32_t pull)
{
    const uint32_t pin_config_mask = 3U << 26;
    GPIOC_PUPDR = (GPIOC_PUPDR & ~pin_config_mask) | ((pull & 3U) << 26);
}

static void uart2_write_byte(uint8_t value)
{
    while ((USART2_SR & USART_SR_TXE) == 0U) {
    }
    USART2_DR = value;
}

static void uart2_write_text(const char *text)
{
    while (*text != '\0') {
        uart2_write_byte((uint8_t)*text++);
    }
}

static void uart2_write_button_state(void)
{
    const uint8_t raw_high = (uint8_t)((GPIOC_IDR & USER_BUTTON_PIN) != 0U);

    /* 中文注释：raw 是 PC13 原始电平；按键语义 pressed 与它相反。 */
    uart2_write_text("raw=");
    uart2_write_text(raw_high != 0U ? "1" : "0");
    uart2_write_text(" pressed=");
    uart2_write_text(raw_high == 0U ? "1\r\n" : "0\r\n");
}

static void run_pull_phase(const char *name, uint32_t pull)
{
    pc13_set_pull(pull);
    uart2_write_text("MODE=");
    uart2_write_text(name);
    uart2_write_text(" (input only); ");
    uart2_write_button_state();

    /* 中文注释：每种内部拉态保持 10 秒，方便同时读取 PC13 对地电压。 */
    for (uint32_t i = 0U; i < 20U; i++) {
        delay_ms(500U);
        uart2_write_button_state();
    }
}

int main(void)
{
    motor_inputs_hold_low();
    pc13_input_init();
    systick_init();
    uart2_init();

    uart2_write_text("B1_PC13_DIAGNOSTIC_READY; motors held low\r\n");
    for (;;) {
        run_pull_phase("NO_PULL", 0U);
        run_pull_phase("PULL_UP", 1U);
        run_pull_phase("PULL_DOWN", 2U);
    }
}

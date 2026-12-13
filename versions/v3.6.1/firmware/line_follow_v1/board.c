#include "board.h"

#include <stdint.h>

#define REG32(addr) (*(volatile uint32_t *)(uintptr_t)(addr))

#define RCC_AHB1ENR REG32(0x40023830U)
#define RCC_APB1ENR REG32(0x40023840U)

#define GPIOA_MODER REG32(0x40020000U)
#define GPIOA_OTYPER REG32(0x40020004U)
#define GPIOA_OSPEEDR REG32(0x40020008U)
#define GPIOA_PUPDR REG32(0x4002000CU)
#define GPIOA_BSRR REG32(0x40020018U)
#define GPIOA_AFRL REG32(0x40020020U)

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

#define USART_SR_TXE (1U << 7)
#define USART_CR1_UE (1U << 13)
#define USART_CR1_TE (1U << 3)
#define LED_PIN (1U << 5)
#define USER_BUTTON_PIN (1U << 13)

static volatile uint32_t g_milliseconds;

void SysTick_Handler(void)
{
    g_milliseconds++;
}

static void systick_init(void)
{
    /* 中文注释：复位后使用 16MHz HSI，产生 1ms 系统节拍。 */
    SYST_CSR = 0U;
    SYST_RVR = 16000U - 1U;
    SYST_CVR = 0U;
    SYST_CSR = 7U;
}

static void uart2_init(void)
{
    /* 中文注释：USART2 PA2 连接板载 ST-LINK 虚拟串口，仅用于输出日志。 */
    const uint32_t pin_mask = (3U << 4);
    const uint32_t af_mask = (15U << 8);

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
    /* 日志发送优先级低于 UART4 接收。 */
    *(volatile uint8_t *)0xE000E426U = 0x80U;
    REG32(0xE000E104U) = 1U << (38 - 32);
}

static void led_init(void)
{
    RCC_AHB1ENR |= (1U << 0);
    (void)RCC_AHB1ENR;
    GPIOA_BSRR = LED_PIN << 16;
    GPIOA_PUPDR &= ~(3U << 10);
    GPIOA_OTYPER &= ~LED_PIN;
    GPIOA_OSPEEDR &= ~(3U << 10);
    GPIOA_MODER = (GPIOA_MODER & ~(3U << 10)) | (1U << 10);
}

static void user_button_init(void)
{
    RCC_AHB1ENR |= (1U << 2);
    (void)RCC_AHB1ENR;

    /* 中文注释：NUCLEO-F446RE 的 R30 4.7k 将 PC13 上拉；B1 按下时经 R29 接地，为低电平。 */
    GPIOC_MODER &= ~(3U << 26);
    GPIOC_PUPDR &= ~(3U << 26);
}

void board_init(void)
{
    systick_init();
    led_init();
    user_button_init();
    uart2_init();
}

uint32_t board_millis(void)
{
    return g_milliseconds;
}

void board_delay_ms(uint32_t duration_ms)
{
    const uint32_t start = g_milliseconds;
    while ((uint32_t)(g_milliseconds - start) < duration_ms) {
        __asm volatile("wfi");
    }
}

uint8_t board_start_button_pressed(void)
{
    /* 中文注释：板载外部电阻提供上拉，按下接地；低电平才表示按下。 */
    return (uint8_t)((GPIOC_IDR & USER_BUTTON_PIN) == 0U);
}

void board_led_set(uint8_t on)
{
    GPIOA_BSRR = on != 0U ? LED_PIN : (LED_PIN << 16);
}

/* 单生产者队列，长日志不再占用整个循线周期。 */
static volatile uint8_t tx[2048];
static volatile uint32_t tx_in, tx_out, tx_drops;

uint32_t board_tx_drops(void) { return tx_drops; }

void USART2_IRQHandler(void)
{
    if (tx_in == tx_out) {
        USART2_CR1 &= ~(1U << 7);
    } else if (USART2_SR & USART_SR_TXE) {
        USART2_DR = tx[tx_out];
        tx_out = (tx_out + 1U) & 2047U;
    }
}

static void uart2_write_byte(uint8_t value)
{
    uint32_t next = (tx_in + 1U) & 2047U;
    if (next == tx_out) {
        tx_drops++;
        return;
    }
    tx[tx_in] = value;
    tx_in = next;
    USART2_CR1 |= 1U << 7;
}

void board_log_text(const char *text)
{
    while (*text != '\0') {
        uart2_write_byte((uint8_t)*text++);
    }
}

void board_log_hex8(uint8_t value)
{
    static const char digits[] = "0123456789ABCDEF";
    uart2_write_byte((uint8_t)digits[(value >> 4) & 0x0FU]);
    uart2_write_byte((uint8_t)digits[value & 0x0FU]);
}

void board_log_u32(uint32_t value)
{
    char digits[10];
    uint32_t count = 0U;

    do {
        digits[count++] = (char)('0' + (value % 10U));
        value /= 10U;
    } while (value != 0U && count < (uint32_t)sizeof(digits));

    while (count > 0U) {
        uart2_write_byte((uint8_t)digits[--count]);
    }
}

void board_log_i32(int32_t value)
{
    if (value < 0) {
        uart2_write_byte((uint8_t)'-');
        board_log_u32((uint32_t)(-value));
    } else {
        board_log_u32((uint32_t)value);
    }
}

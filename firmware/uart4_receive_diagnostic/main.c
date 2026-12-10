#include "../line_follow_v1/board.h"

#include <stdint.h>

#define REG32(addr) (*(volatile uint32_t *)(uintptr_t)(addr))

#define RCC_AHB1ENR REG32(0x40023830U)
#define RCC_APB1ENR REG32(0x40023840U)
#define GPIOC_MODER REG32(0x40020800U)
#define GPIOC_PUPDR REG32(0x4002080CU)
#define GPIOC_AFRH REG32(0x40020824U)

#define UART4_SR REG32(0x40004C00U)
#define UART4_DR REG32(0x40004C04U)
#define UART4_BRR REG32(0x40004C08U)
#define UART4_CR1 REG32(0x40004C0CU)
#define UART4_CR2 REG32(0x40004C10U)
#define UART4_CR3 REG32(0x40004C14U)

#define UART_SR_PE (1U << 0)
#define UART_SR_FE (1U << 1)
#define UART_SR_NE (1U << 2)
#define UART_SR_ORE (1U << 3)
#define UART_SR_RXNE (1U << 5)
#define UART_CR1_RE (1U << 2)
#define UART_CR1_UE (1U << 13)

#define RECENT_BYTES_SIZE 12U
#define REPORT_INTERVAL_MS 1000U
#define RX_LED_HOLD_MS 300U

static uint8_t g_recent_bytes[RECENT_BYTES_SIZE];
static uint32_t g_total_bytes;
static uint32_t g_overrun_errors;
static uint32_t g_framing_errors;
static uint32_t g_noise_errors;
static uint32_t g_parity_errors;
static uint32_t g_last_rx_ms;
static uint32_t g_last_report_ms;
static uint8_t g_recent_count;
static uint8_t g_recent_next;
static uint8_t g_received_any_byte;

static void uart4_rx_init(void)
{
    const uint32_t pc11_mask = 3U << 22;

    /* 中文注释：只把 PC11 配成 UART4_RX；PC10 保持输入，不驱动相机 RX。 */
    RCC_AHB1ENR |= 1U << 2;
    RCC_APB1ENR |= 1U << 19;
    (void)RCC_APB1ENR;

    GPIOC_MODER = (GPIOC_MODER & ~pc11_mask) | (2U << 22);
    GPIOC_PUPDR = (GPIOC_PUPDR & ~pc11_mask) | (1U << 22);
    GPIOC_AFRH = (GPIOC_AFRH & ~(15U << 28)) | (8U << 28);

    /* 中文注释：NUCLEO 默认 HSI 为 16 MHz，BRR=139 对应约 115200、8N1。 */
    UART4_CR1 = 0U;
    UART4_CR2 = 0U;
    UART4_CR3 = 0U;
    UART4_BRR = 139U;
    UART4_CR1 = UART_CR1_UE | UART_CR1_RE;
}

static void remember_byte(uint8_t value)
{
    g_recent_bytes[g_recent_next] = value;
    g_recent_next = (uint8_t)((g_recent_next + 1U) % RECENT_BYTES_SIZE);
    if (g_recent_count < RECENT_BYTES_SIZE) {
        g_recent_count++;
    }
    g_total_bytes++;
    g_last_rx_ms = board_millis();
    g_received_any_byte = 1U;
}

static void read_uart4(void)
{
    const uint32_t status = UART4_SR;
    const uint32_t error_mask = UART_SR_ORE | UART_SR_FE | UART_SR_NE | UART_SR_PE;

    if ((status & UART_SR_ORE) != 0U) g_overrun_errors++;
    if ((status & UART_SR_FE) != 0U) g_framing_errors++;
    if ((status & UART_SR_NE) != 0U) g_noise_errors++;
    if ((status & UART_SR_PE) != 0U) g_parity_errors++;

    /* 中文注释：读 SR 后读 DR 可清除 STM32 USART 的接收错误标志。 */
    if ((status & (UART_SR_RXNE | error_mask)) != 0U) {
        const uint8_t value = (uint8_t)UART4_DR;
        if ((status & UART_SR_RXNE) != 0U) {
            remember_byte(value);
        }
    }
}

static void log_status(void)
{
    board_log_text("UART4_RX total=");
    board_log_u32(g_total_bytes);
    board_log_text(" ORE=");
    board_log_u32(g_overrun_errors);
    board_log_text(" FE=");
    board_log_u32(g_framing_errors);
    board_log_text(" NE=");
    board_log_u32(g_noise_errors);
    board_log_text(" PE=");
    board_log_u32(g_parity_errors);
    board_log_text(" last=");

    if (g_received_any_byte == 0U) {
        board_log_text("none");
    } else {
        /* 中文注释：按接收先后打印最近字节，便于判断是否收到测试标记。 */
        const uint8_t oldest = (uint8_t)((g_recent_next + RECENT_BYTES_SIZE - g_recent_count) %
                                         RECENT_BYTES_SIZE);
        for (uint8_t i = 0U; i < g_recent_count; i++) {
            const uint8_t index = (uint8_t)((oldest + i) % RECENT_BYTES_SIZE);
            board_log_hex8(g_recent_bytes[index]);
            if ((uint8_t)(i + 1U) < g_recent_count) board_log_text(" ");
        }
    }
    board_log_text("\r\n");
}

int main(void)
{
    board_init();
    uart4_rx_init();
    board_log_text("UART4_RX_LISTEN_READY baud=115200 pin=PC11_AF8 rx_only motors_untouched\r\n");

    for (;;) {
        const uint32_t now = board_millis();
        read_uart4();
        board_led_set((uint8_t)(g_received_any_byte != 0U &&
                                (uint32_t)(now - g_last_rx_ms) < RX_LED_HOLD_MS));

        if ((uint32_t)(now - g_last_report_ms) >= REPORT_INTERVAL_MS) {
            g_last_report_ms = now;
            log_status();
        }
    }
}

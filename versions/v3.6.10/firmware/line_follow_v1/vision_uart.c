#include "vision_uart.h"
#include "board.h"

#include <stdint.h>

#define REG32(addr) (*(volatile uint32_t *)(uintptr_t)(addr))

#define RCC_AHB1ENR REG32(0x40023830U)
#define RCC_APB1ENR REG32(0x40023840U)

#define GPIOC_MODER REG32(0x40020800U)
#define GPIOC_PUPDR REG32(0x4002080CU)
#define GPIOC_IDR REG32(0x40020810U)
#define GPIOC_AFRH  REG32(0x40020824U)

/* 中文注释：UART4 接收 MaixCAM2 侧口红线 TX -> NUCLEO CN7-2 / PC11 / UART4_RX (AF8)。 */
#define UART4_SR  REG32(0x40004C00U)
#define UART4_DR  REG32(0x40004C04U)
#define UART4_BRR REG32(0x40004C08U)
#define UART4_CR1 REG32(0x40004C0CU)
#define UART4_CR2 REG32(0x40004C10U)
#define UART4_CR3 REG32(0x40004C14U)

#define UART_SR_RXNE (1U << 5)
#define UART_SR_ORE  (1U << 3)
#define UART_SR_NF   (1U << 2)
#define UART_SR_FE   (1U << 1)
#define UART_SR_PE   (1U << 0)

#define VISION_FRAME_LEN 12U
#define VISION_FRESH_TIMEOUT_MS 180U

static uint8_t g_rx_buf[VISION_FRAME_LEN];
static uint8_t g_rx_idx;
static VisionTelemetry g_telemetry;

/* 中断仅存字节和到达时刻。主循环解析，I²C 等待期间仍能接收。 */
static volatile struct { uint32_t ms; uint8_t byte, error; } rx[256];
static volatile uint32_t rx_in, rx_out, ore, framing, overflow, received;
void UART4_IRQHandler(void)
{
    uint32_t sr = UART4_SR;
    uint8_t byte = (uint8_t)UART4_DR;
    uint32_t error = sr & (UART_SR_ORE | UART_SR_NF | UART_SR_FE | UART_SR_PE);
    if (sr & UART_SR_ORE) ore++;
    if (sr & (UART_SR_NF | UART_SR_FE | UART_SR_PE)) framing++;
    if (!(sr & UART_SR_RXNE) && !error) return;
    if (sr & UART_SR_RXNE) received++;
    uint32_t next = (rx_in + 1U) & 255U;
    if (next == rx_out) { overflow++; return; }
    rx[rx_in].byte = byte;
    rx[rx_in].error = (uint8_t)error;
    rx[rx_in].ms = board_millis();
    rx_in = next;
}

static uint16_t crc16_ccitt(const uint8_t *data, uint32_t length)
{
    uint16_t crc = 0xFFFFU;
    for (uint32_t i = 0U; i < length; i++) {
        crc ^= (uint16_t)((uint16_t)data[i] << 8);
        for (uint32_t bit = 0U; bit < 8U; bit++) {
            if ((crc & 0x8000U) != 0U) {
                crc = (uint16_t)((crc << 1) ^ 0x1021U);
            } else {
                crc <<= 1;
            }
        }
    }
    return crc;
}

void vision_uart_init(void)
{
    /* 中文注释：使能 GPIOC 与 UART4 时钟；PC11 配为 AF8(UART4_RX)，PC10 保持输入不驱动。 */
    RCC_AHB1ENR |= (1U << 2);
    RCC_APB1ENR |= (1U << 19);
    (void)RCC_APB1ENR;

    GPIOC_MODER &= ~((3U << 20) | (3U << 22));
    GPIOC_MODER |= (2U << 22);
    GPIOC_PUPDR &= ~((3U << 20) | (3U << 22));
    GPIOC_PUPDR |= (1U << 22);
    GPIOC_AFRH &= ~(15U << 12);
    GPIOC_AFRH |= (8U << 12);

    /* 中文注释：16 MHz HSI 下 BRR=139 对应 115200 baud，8N1，仅使能接收 RE。 */
    UART4_CR1 = 0U;
    UART4_CR2 = 0U;
    UART4_CR3 = 0U;
    UART4_BRR = 139U;
    REG32(0xE000E104U) = 1U << (52 - 32);
    UART4_CR1 = (1U << 13) | (1U << 5) | (1U << 2);

    g_rx_idx = 0U;
    g_telemetry.valid = 0U;
    g_telemetry.rx_ok_count = 0U;
    g_telemetry.rx_crc_err_count = 0U;
    g_telemetry.last_rx_ms = 0U;
}

static void process_rx_byte(uint8_t byte, uint32_t now_ms)
{
    if (g_rx_idx == 0U) {
        if (byte == 0xAAU) {
            g_rx_buf[0] = byte;
            g_rx_idx = 1U;
        }
        return;
    }

    if (g_rx_idx == 1U) {
        if (byte == 0x55U) {
            g_rx_buf[1] = byte;
            g_rx_idx = 2U;
        } else if (byte == 0xAAU) {
            g_rx_buf[0] = 0xAAU;
            g_rx_idx = 1U;
        } else {
            g_rx_idx = 0U;
        }
        return;
    }

    g_rx_buf[g_rx_idx++] = byte;
    if (g_rx_idx < VISION_FRAME_LEN) {
        return;
    }

    g_rx_idx = 0U;
    const uint16_t expected_crc = crc16_ccitt(g_rx_buf, 10U);
    const uint16_t received_crc =
        (uint16_t)(((uint16_t)g_rx_buf[10] << 8) | g_rx_buf[11]);

    if (expected_crc != received_crc) {
        g_telemetry.rx_crc_err_count++;
        return;
    }

    uint8_t flags = g_rx_buf[3];
    int8_t curve = (int8_t)g_rx_buf[4], offset = (int8_t)g_rx_buf[5];
    uint8_t warn = flags & VISION_FLAG_WARN;
    if (!(flags & VISION_FLAG_V32) || curve < -100 || curve > 100 ||
        offset < -100 || offset > 100 || g_rx_buf[7] > 100U || g_rx_buf[8] > 100U ||
        (warn && (!g_rx_buf[7] || !g_rx_buf[9] || g_rx_buf[6] < 5U || g_rx_buf[6] > 41U)) ||
        (!warn && ((flags & (VISION_FLAG_OBS_VALID | VISION_FLAG_UNCERTAIN)) ||
                   offset || g_rx_buf[7] || g_rx_buf[9] || g_rx_buf[6] != 255U)) ||
        ((flags & VISION_FLAG_OBS_VALID) && ((flags & VISION_FLAG_UNCERTAIN) || g_rx_buf[6] > 40U))) {
        g_telemetry.invalid++;
        return;
    }
    if (g_telemetry.valid) {
        uint8_t jump = (uint8_t)(g_rx_buf[2] - g_telemetry.seq);
        uint32_t dt = now_ms - g_telemetry.last_rx_ms;
        if (jump == 0U && dt <= VISION_FRESH_TIMEOUT_MS) {
            g_telemetry.duplicates++;
            return;
        }
        if (jump > 1U) g_telemetry.gaps += jump - 1U;
        if (dt > g_telemetry.max_gap_ms) g_telemetry.max_gap_ms = dt;
    }
    g_telemetry.track_id = g_rx_buf[9];
    g_telemetry.valid = 1U;
    g_telemetry.seq = g_rx_buf[2];
    g_telemetry.flags = g_rx_buf[3];
    g_telemetry.curve_hint = (int8_t)g_rx_buf[4];
    g_telemetry.obs_offset = (int8_t)g_rx_buf[5];
    g_telemetry.obs_dist_cm = g_rx_buf[6];
    g_telemetry.obs_width_pct = g_rx_buf[7];
    g_telemetry.confidence = g_rx_buf[8];
    g_telemetry.rx_ok_count++;
    g_telemetry.last_rx_ms = now_ms;
}

void vision_uart_poll(uint32_t now_ms)
{
    (void)now_ms;
    /* 主循环被动采样 CN7 两个信号脚，不改复用。变化计数只表示观察到的边沿。 */
    static uint32_t prev;
    static uint8_t sampled;
    uint32_t pins = GPIOC_IDR;
    if (sampled) {
        if ((pins ^ prev) & (1U << 11)) g_telemetry.pc11_edges++;
        if ((pins ^ prev) & (1U << 10)) g_telemetry.pc10_edges++;
    }
    prev = pins;
    sampled = 1U;
    g_telemetry.bytes = received;
    const uint32_t end = rx_in;
    while (rx_out != end) {
        if (rx[rx_out].error) g_rx_idx = 0U;
        else process_rx_byte(rx[rx_out].byte, rx[rx_out].ms);
        rx_out = (rx_out + 1U) & 255U;
    }
    g_telemetry.ore = ore;
    g_telemetry.framing = framing;
    g_telemetry.overflow = overflow;
}

const VisionTelemetry *vision_uart_get_state(uint32_t now_ms, uint8_t *is_fresh)
{
    /* 中文注释：中断采样时可能出现 last_rx_ms 略大于主循环快照 now_ms，按 0ms 龄处理防止无符号下溢。 */
    if (g_telemetry.valid != 0U) {
        const int32_t diff_ms = (int32_t)(now_ms - g_telemetry.last_rx_ms);
        const uint32_t age_ms = (diff_ms <= 0) ? 0U : (uint32_t)diff_ms;
        if (age_ms <= VISION_FRESH_TIMEOUT_MS) {
            *is_fresh = 1U;
            return &g_telemetry;
        }
    }
    *is_fresh = 0U;
    return &g_telemetry;
}

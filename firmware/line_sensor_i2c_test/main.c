#include <stdint.h>

/* 中文注释：NUCLEO-F446RE 复位后使用 16 MHz HSI；I2C1 以标准模式 100 kHz 工作。 */
#define REG32(addr) (*(volatile uint32_t *)(uintptr_t)(addr))

#define RCC_AHB1ENR REG32(0x40023830U)
#define RCC_APB1ENR REG32(0x40023840U)

#define GPIOA_MODER REG32(0x40020000U)
#define GPIOA_AFRL REG32(0x40020020U)

#define GPIOB_MODER REG32(0x40020400U)
#define GPIOB_OTYPER REG32(0x40020404U)
#define GPIOB_OSPEEDR REG32(0x40020408U)
#define GPIOB_PUPDR REG32(0x4002040CU)
#define GPIOB_AFRH REG32(0x40020424U)
#define GPIOB_BSRR REG32(0x40020418U)

#define I2C1_CR1 REG32(0x40005400U)
#define I2C1_CR2 REG32(0x40005404U)
#define I2C1_OAR1 REG32(0x40005408U)
#define I2C1_DR REG32(0x40005410U)
#define I2C1_SR1 REG32(0x40005414U)
#define I2C1_SR2 REG32(0x40005418U)
#define I2C1_CCR REG32(0x4000541CU)
#define I2C1_TRISE REG32(0x40005420U)

#define USART2_SR REG32(0x40004400U)
#define USART2_DR REG32(0x40004404U)
#define USART2_BRR REG32(0x40004408U)
#define USART2_CR1 REG32(0x4000440CU)
#define USART2_CR2 REG32(0x40004410U)
#define USART2_CR3 REG32(0x40004414U)

#define SYST_CSR REG32(0xE000E010U)
#define SYST_RVR REG32(0xE000E014U)
#define SYST_CVR REG32(0xE000E018U)

#define I2C_CR1_PE (1U << 0)
#define I2C_CR1_START (1U << 8)
#define I2C_CR1_STOP (1U << 9)
#define I2C_CR1_ACK (1U << 10)
#define I2C_CR1_SWRST (1U << 15)

#define I2C_SR1_SB (1U << 0)
#define I2C_SR1_ADDR (1U << 1)
#define I2C_SR1_BTF (1U << 2)
#define I2C_SR1_RXNE (1U << 6)
#define I2C_SR1_TXE (1U << 7)
#define I2C_SR1_BERR (1U << 8)
#define I2C_SR1_ARLO (1U << 9)
#define I2C_SR1_AF (1U << 10)
#define I2C_SR1_OVR (1U << 11)
#define I2C_SR2_BUSY (1U << 1)

#define USART_SR_TXE (1U << 7)
#define USART_CR1_UE (1U << 13)
#define USART_CR1_TE (1U << 3)

#define LINE_SENSOR_ADDRESS 0x12U
#define LINE_SENSOR_DATA_REGISTER 0x30U
#define I2C_TIMEOUT_MS 50U
#define RETRY_INTERVAL_MS 300U
#define MOTOR_INPUT_MASK ((1U << 3) | (1U << 5) | (1U << 4) | (1U << 10))

typedef enum {
    I2C_RESULT_OK = 0,
    I2C_RESULT_NACK,
    I2C_RESULT_TIMEOUT,
    I2C_RESULT_BUS_ERROR,
    I2C_RESULT_BUSY
} I2cResult;

typedef enum {
    I2C_STAGE_IDLE = 0,
    I2C_STAGE_START_WRITE,
    I2C_STAGE_ADDRESS_WRITE,
    I2C_STAGE_REGISTER_WRITE,
    I2C_STAGE_STOP_WRITE,
    I2C_STAGE_START_READ,
    I2C_STAGE_ADDRESS_READ,
    I2C_STAGE_DATA_READ,
    I2C_STAGE_STOP_READ
} I2cStage;

static volatile uint32_t g_milliseconds;

void SysTick_Handler(void)
{
    g_milliseconds++;
}

static void systick_init(void)
{
    /* 中文注释：用 16 MHz HSI 产生 1 ms 时基，给 I2C 等待加超时保护。 */
    SYST_CSR = 0U;
    SYST_RVR = 16000U - 1U;
    SYST_CVR = 0U;
    SYST_CSR = 7U;
}

static void delay_ms(uint32_t duration_ms)
{
    const uint32_t start = g_milliseconds;
    while ((uint32_t)(g_milliseconds - start) < duration_ms) {
    }
}

static void uart2_init(void)
{
    /* 中文注释：NUCLEO 的 ST-LINK 虚拟串口连接到 USART2 PA2/PA3。 */
    RCC_AHB1ENR |= (1U << 0);
    RCC_APB1ENR |= (1U << 17);
    (void)RCC_APB1ENR;

    GPIOA_MODER &= ~((3U << 4) | (3U << 6));
    GPIOA_MODER |= (2U << 4) | (2U << 6);
    GPIOA_AFRL &= ~((15U << 8) | (15U << 12));
    GPIOA_AFRL |= (7U << 8) | (7U << 12);

    /* 中文注释：16 MHz HSI 下 BRR=139，串口为 115200、8N1。 */
    USART2_CR1 = 0U;
    USART2_CR2 = 0U;
    USART2_CR3 = 0U;
    USART2_BRR = 139U;
    USART2_CR1 = USART_CR1_UE | USART_CR1_TE;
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

static void uart2_write_hex8(uint8_t value)
{
    static const char digits[] = "0123456789ABCDEF";
    uart2_write_byte((uint8_t)digits[(value >> 4) & 0x0FU]);
    uart2_write_byte((uint8_t)digits[value & 0x0FU]);
}

static void motor_inputs_safe_low(void)
{
    const uint32_t pins[] = {3U, 5U, 4U, 10U};
    uint32_t config_mask = 0U;
    uint32_t pulldown_bits = 0U;
    uint32_t output_mode_bits = 0U;

    /* 中文注释：先把四个 AT8236 控制脚的输出锁存值清零，再设为推挽低电平。 */
    RCC_AHB1ENR |= (1U << 1);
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

static void i2c_clear_sr1_flags(uint32_t flags)
{
    /* 中文注释：STM32F4 的 BERR、ARLO、AF、OVR 等标志通过向对应位写 0 清除。 */
    I2C1_SR1 = I2C1_SR1 & ~flags;
}

static void i2c_init(void)
{
    uint32_t pin_mask = (3U << 16) | (3U << 18);
    uint32_t af_mask = (15U << 0) | (15U << 4);

    RCC_AHB1ENR |= (1U << 1);
    RCC_APB1ENR |= (1U << 21);
    (void)RCC_APB1ENR;

    /* 中文注释：PB8/PB9 配置为 I2C1 SCL/SDA 的 AF4 开漏脚，并启用弱上拉。 */
    GPIOB_MODER = (GPIOB_MODER & ~pin_mask) | (2U << 16) | (2U << 18);
    GPIOB_OTYPER |= (1U << 8) | (1U << 9);
    GPIOB_OSPEEDR = (GPIOB_OSPEEDR & ~pin_mask) | (2U << 16) | (2U << 18);
    GPIOB_PUPDR = (GPIOB_PUPDR & ~pin_mask) | (1U << 16) | (1U << 18);
    GPIOB_AFRH = (GPIOB_AFRH & ~af_mask) | (4U << 0) | (4U << 4);

    /* 中文注释：复位 I2C1 外设；APB1 为 16 MHz，标准模式 CCR=80 对应 100 kHz。 */
    I2C1_CR1 = 0U;
    I2C1_CR1 = I2C_CR1_SWRST;
    I2C1_CR1 = 0U;
    I2C1_CR2 = 16U;
    I2C1_OAR1 = 1U << 14;
    I2C1_CCR = 80U;
    I2C1_TRISE = 17U;
    i2c_clear_sr1_flags(I2C_SR1_BERR | I2C_SR1_ARLO | I2C_SR1_AF | I2C_SR1_OVR);
    I2C1_CR1 = I2C_CR1_PE | I2C_CR1_ACK;
}

static I2cResult i2c_wait_sr1(uint32_t expected_flag)
{
    const uint32_t start = g_milliseconds;

    for (;;) {
        const uint32_t status = I2C1_SR1;
        if ((status & I2C_SR1_AF) != 0U) {
            i2c_clear_sr1_flags(I2C_SR1_AF);
            return I2C_RESULT_NACK;
        }
        if ((status & (I2C_SR1_BERR | I2C_SR1_ARLO | I2C_SR1_OVR)) != 0U) {
            i2c_clear_sr1_flags(status & (I2C_SR1_BERR | I2C_SR1_ARLO | I2C_SR1_OVR));
            return I2C_RESULT_BUS_ERROR;
        }
        if ((status & expected_flag) != 0U) {
            return I2C_RESULT_OK;
        }
        if ((uint32_t)(g_milliseconds - start) >= I2C_TIMEOUT_MS) {
            return I2C_RESULT_TIMEOUT;
        }
    }
}

static I2cResult i2c_wait_cr1_clear(uint32_t mask)
{
    const uint32_t start = g_milliseconds;
    while ((I2C1_CR1 & mask) != 0U) {
        if ((uint32_t)(g_milliseconds - start) >= I2C_TIMEOUT_MS) {
            return I2C_RESULT_TIMEOUT;
        }
    }
    return I2C_RESULT_OK;
}

static I2cResult i2c_wait_bus_idle(void)
{
    const uint32_t start = g_milliseconds;
    while ((I2C1_SR2 & I2C_SR2_BUSY) != 0U) {
        if ((uint32_t)(g_milliseconds - start) >= I2C_TIMEOUT_MS) {
            return I2C_RESULT_BUSY;
        }
    }
    return I2C_RESULT_OK;
}

static I2cResult i2c_start(void)
{
    I2C1_CR1 |= I2C_CR1_START;
    return i2c_wait_sr1(I2C_SR1_SB);
}

static void i2c_clear_address(void)
{
    /* 中文注释：按 STM32F4 手册先读 SR1，再读 SR2，以清除 ADDR。 */
    (void)I2C1_SR1;
    (void)I2C1_SR2;
}

static void i2c_abort_transaction(void)
{
    /* 中文注释：失败时结束当前 I2C 事务，恢复 ACK，避免后续轮询继承错误状态。 */
    I2C1_CR1 |= I2C_CR1_STOP;
    I2C1_CR1 |= I2C_CR1_ACK;
    (void)i2c_wait_cr1_clear(I2C_CR1_STOP);
    i2c_clear_sr1_flags(I2C_SR1_BERR | I2C_SR1_ARLO | I2C_SR1_AF | I2C_SR1_OVR);
}

static I2cResult i2c_read_sensor(uint8_t *sensor_bits, I2cStage *failed_stage)
{
    I2cResult result;

    *failed_stage = I2C_STAGE_IDLE;
    result = i2c_wait_bus_idle();
    if (result != I2C_RESULT_OK) return result;

    *failed_stage = I2C_STAGE_START_WRITE;
    result = i2c_start();
    if (result != I2C_RESULT_OK) goto fail;

    *failed_stage = I2C_STAGE_ADDRESS_WRITE;
    I2C1_DR = (uint32_t)(LINE_SENSOR_ADDRESS << 1);
    result = i2c_wait_sr1(I2C_SR1_ADDR);
    if (result != I2C_RESULT_OK) goto fail;
    i2c_clear_address();

    *failed_stage = I2C_STAGE_REGISTER_WRITE;
    I2C1_DR = LINE_SENSOR_DATA_REGISTER;
    result = i2c_wait_sr1(I2C_SR1_BTF);
    if (result != I2C_RESULT_OK) goto fail;

    *failed_stage = I2C_STAGE_STOP_WRITE;
    I2C1_CR1 |= I2C_CR1_STOP;
    result = i2c_wait_cr1_clear(I2C_CR1_STOP);
    if (result != I2C_RESULT_OK) goto fail;
    result = i2c_wait_bus_idle();
    if (result != I2C_RESULT_OK) goto fail;

    /* 中文注释：按模块示例在写入寄存器地址后等待 10 ms，再单独读取 1 字节。 */
    delay_ms(10U);

    *failed_stage = I2C_STAGE_START_READ;
    result = i2c_start();
    if (result != I2C_RESULT_OK) goto fail;

    *failed_stage = I2C_STAGE_ADDRESS_READ;
    I2C1_DR = (uint32_t)((LINE_SENSOR_ADDRESS << 1) | 1U);
    result = i2c_wait_sr1(I2C_SR1_ADDR);
    if (result != I2C_RESULT_OK) goto fail;

    /* 中文注释：只读 1 字节；按 RM0390 在清 ADDR 前关闭 ACK，再发 STOP。 */
    I2C1_CR1 &= ~I2C_CR1_ACK;
    i2c_clear_address();
    I2C1_CR1 |= I2C_CR1_STOP;

    *failed_stage = I2C_STAGE_DATA_READ;
    result = i2c_wait_sr1(I2C_SR1_RXNE);
    if (result != I2C_RESULT_OK) goto fail;
    *sensor_bits = (uint8_t)(I2C1_DR & 0xFFU);

    *failed_stage = I2C_STAGE_STOP_READ;
    result = i2c_wait_cr1_clear(I2C_CR1_STOP);
    I2C1_CR1 |= I2C_CR1_ACK;
    if (result != I2C_RESULT_OK) goto fail;
    return I2C_RESULT_OK;

fail:
    i2c_abort_transaction();
    return result;
}

static const char *i2c_stage_name(I2cStage stage)
{
    switch (stage) {
    case I2C_STAGE_IDLE: return "BUS_IDLE";
    case I2C_STAGE_START_WRITE: return "START_W";
    case I2C_STAGE_ADDRESS_WRITE: return "ADDR_W";
    case I2C_STAGE_REGISTER_WRITE: return "REG_W";
    case I2C_STAGE_STOP_WRITE: return "STOP_W";
    case I2C_STAGE_START_READ: return "START_R";
    case I2C_STAGE_ADDRESS_READ: return "ADDR_R";
    case I2C_STAGE_DATA_READ: return "DATA_R";
    case I2C_STAGE_STOP_READ: return "STOP_R";
    default: return "UNKNOWN";
    }
}

static const char *i2c_result_name(I2cResult result)
{
    switch (result) {
    case I2C_RESULT_NACK: return "NACK";
    case I2C_RESULT_TIMEOUT: return "TIMEOUT";
    case I2C_RESULT_BUS_ERROR: return "BUS_ERROR";
    case I2C_RESULT_BUSY: return "BUS_BUSY";
    case I2C_RESULT_OK: return "OK";
    default: return "UNKNOWN";
    }
}

static void print_sensor_value(uint8_t value)
{
    uart2_write_text("I2C_OK addr=0x12 reg=0x30 raw=0x");
    uart2_write_hex8(value);
    uart2_write_text(" bits=");
    for (uint32_t channel = 0U; channel < 8U; channel++) {
        const uint8_t bit = (uint8_t)((value >> (7U - channel)) & 1U);
        uart2_write_byte((uint8_t)('0' + bit));
    }
    uart2_write_text(" X1=");
    for (uint32_t channel = 0U; channel < 8U; channel++) {
        const uint8_t bit = (uint8_t)((value >> (7U - channel)) & 1U);
        uart2_write_byte((uint8_t)('0' + bit));
        if (channel < 7U) {
            uart2_write_text(" X");
            uart2_write_byte((uint8_t)('2' + channel));
            uart2_write_byte('=');
        }
    }
    uart2_write_text("\r\n");
}

static void print_i2c_error(I2cResult result, I2cStage stage)
{
    uart2_write_text("I2C_ERR stage=");
    uart2_write_text(i2c_stage_name(stage));
    uart2_write_text(" code=");
    uart2_write_text(i2c_result_name(result));
    uart2_write_text(" sr1=0x");
    uart2_write_hex8((uint8_t)(I2C1_SR1 >> 8));
    uart2_write_hex8((uint8_t)I2C1_SR1);
    uart2_write_text(" sr2=0x");
    uart2_write_hex8((uint8_t)(I2C1_SR2 >> 8));
    uart2_write_hex8((uint8_t)I2C1_SR2);
    uart2_write_text("\r\n");
}

int main(void)
{
    /* 中文注释：定时器先启动，随后先把电机输入确定为低，再初始化串口和 I2C。 */
    systick_init();
    motor_inputs_safe_low();
    uart2_init();
    i2c_init();

    uart2_write_text("LINE_I2C_TEST_READY; motors low; addr=0x12 reg=0x30\r\n");

    for (;;) {
        uint8_t value = 0U;
        I2cStage failed_stage = I2C_STAGE_IDLE;
        const I2cResult result = i2c_read_sensor(&value, &failed_stage);
        if (result == I2C_RESULT_OK) {
            print_sensor_value(value);
        } else {
            print_i2c_error(result, failed_stage);
        }
        delay_ms(RETRY_INTERVAL_MS);
    }
}

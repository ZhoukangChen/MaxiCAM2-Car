#include "line_sensor.h"

#include "board.h"

#include <stdint.h>

#define REG32(addr) (*(volatile uint32_t *)(uintptr_t)(addr))

#define RCC_AHB1ENR REG32(0x40023830U)
#define RCC_APB1ENR REG32(0x40023840U)

#define GPIOB_MODER REG32(0x40020400U)
#define GPIOB_OTYPER REG32(0x40020404U)
#define GPIOB_OSPEEDR REG32(0x40020408U)
#define GPIOB_PUPDR REG32(0x4002040CU)
#define GPIOB_AFRH REG32(0x40020424U)

#define I2C1_CR1 REG32(0x40005400U)
#define I2C1_CR2 REG32(0x40005404U)
#define I2C1_OAR1 REG32(0x40005408U)
#define I2C1_DR REG32(0x40005410U)
#define I2C1_SR1 REG32(0x40005414U)
#define I2C1_SR2 REG32(0x40005418U)
#define I2C1_CCR REG32(0x4000541CU)
#define I2C1_TRISE REG32(0x40005420U)

#define I2C_CR1_PE (1U << 0)
#define I2C_CR1_START (1U << 8)
#define I2C_CR1_STOP (1U << 9)
#define I2C_CR1_ACK (1U << 10)
#define I2C_CR1_SWRST (1U << 15)

#define I2C_SR1_SB (1U << 0)
#define I2C_SR1_ADDR (1U << 1)
#define I2C_SR1_BTF (1U << 2)
#define I2C_SR1_RXNE (1U << 6)
#define I2C_SR1_BERR (1U << 8)
#define I2C_SR1_ARLO (1U << 9)
#define I2C_SR1_AF (1U << 10)
#define I2C_SR1_OVR (1U << 11)
#define I2C_SR2_BUSY (1U << 1)

#define LINE_SENSOR_ADDRESS 0x12U
#define LINE_SENSOR_DATA_REGISTER 0x30U
#define I2C_TIMEOUT_MS 50U

static void i2c_clear_sr1_flags(uint32_t flags)
{
    /* 中文注释：STM32F4 的错误标志通过向对应位写 0 清除。 */
    I2C1_SR1 = I2C1_SR1 & ~flags;
}

void line_sensor_init(void)
{
    const uint32_t pin_mask = (3U << 16) | (3U << 18);
    const uint32_t af_mask = (15U << 0) | (15U << 4);

    RCC_AHB1ENR |= (1U << 1);
    RCC_APB1ENR |= (1U << 21);
    (void)RCC_APB1ENR;

    /* 中文注释：PB8/PB9 配置为 I2C1 AF4 开漏脚，配合模块上拉。 */
    GPIOB_MODER = (GPIOB_MODER & ~pin_mask) | (2U << 16) | (2U << 18);
    GPIOB_OTYPER |= (1U << 8) | (1U << 9);
    GPIOB_OSPEEDR = (GPIOB_OSPEEDR & ~pin_mask) | (2U << 16) | (2U << 18);
    GPIOB_PUPDR = (GPIOB_PUPDR & ~pin_mask) | (1U << 16) | (1U << 18);
    GPIOB_AFRH = (GPIOB_AFRH & ~af_mask) | (4U << 0) | (4U << 4);

    /* 中文注释：复位 I2C1；16MHz PCLK1、CCR=80 对应标准模式 100kHz。 */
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

static LineSensorResult i2c_wait_sr1(uint32_t expected_flag)
{
    const uint32_t start = board_millis();

    for (;;) {
        const uint32_t status = I2C1_SR1;
        if ((status & I2C_SR1_AF) != 0U) {
            i2c_clear_sr1_flags(I2C_SR1_AF);
            return LINE_SENSOR_NACK;
        }
        if ((status & (I2C_SR1_BERR | I2C_SR1_ARLO | I2C_SR1_OVR)) != 0U) {
            i2c_clear_sr1_flags(status & (I2C_SR1_BERR | I2C_SR1_ARLO | I2C_SR1_OVR));
            return LINE_SENSOR_BUS_ERROR;
        }
        if ((status & expected_flag) != 0U) {
            return LINE_SENSOR_OK;
        }
        if ((uint32_t)(board_millis() - start) >= I2C_TIMEOUT_MS) {
            return LINE_SENSOR_TIMEOUT;
        }
    }
}

static LineSensorResult i2c_wait_cr1_clear(uint32_t mask)
{
    const uint32_t start = board_millis();
    while ((I2C1_CR1 & mask) != 0U) {
        if ((uint32_t)(board_millis() - start) >= I2C_TIMEOUT_MS) {
            return LINE_SENSOR_TIMEOUT;
        }
    }
    return LINE_SENSOR_OK;
}

static LineSensorResult i2c_wait_bus_idle(void)
{
    const uint32_t start = board_millis();
    while ((I2C1_SR2 & I2C_SR2_BUSY) != 0U) {
        if ((uint32_t)(board_millis() - start) >= I2C_TIMEOUT_MS) {
            return LINE_SENSOR_BUS_BUSY;
        }
    }
    return LINE_SENSOR_OK;
}

static LineSensorResult i2c_start(void)
{
    I2C1_CR1 |= I2C_CR1_START;
    return i2c_wait_sr1(I2C_SR1_SB);
}

static void i2c_clear_address(void)
{
    /* 中文注释：按 STM32F4 手册先读 SR1，再读 SR2 清除 ADDR 标志。 */
    (void)I2C1_SR1;
    (void)I2C1_SR2;
}

static void i2c_abort_transaction(void)
{
    I2C1_CR1 |= I2C_CR1_STOP;
    I2C1_CR1 |= I2C_CR1_ACK;
    (void)i2c_wait_cr1_clear(I2C_CR1_STOP);
    i2c_clear_sr1_flags(I2C_SR1_BERR | I2C_SR1_ARLO | I2C_SR1_AF | I2C_SR1_OVR);
}

LineSensorResult line_sensor_read(uint8_t *raw, LineSensorStage *failed_stage)
{
    LineSensorResult result;

    *failed_stage = LINE_SENSOR_STAGE_IDLE;
    result = i2c_wait_bus_idle();
    if (result != LINE_SENSOR_OK) return result;

    *failed_stage = LINE_SENSOR_STAGE_START_WRITE;
    result = i2c_start();
    if (result != LINE_SENSOR_OK) goto fail;

    *failed_stage = LINE_SENSOR_STAGE_ADDRESS_WRITE;
    I2C1_DR = (uint32_t)(LINE_SENSOR_ADDRESS << 1);
    result = i2c_wait_sr1(I2C_SR1_ADDR);
    if (result != LINE_SENSOR_OK) goto fail;
    i2c_clear_address();

    *failed_stage = LINE_SENSOR_STAGE_REGISTER_WRITE;
    I2C1_DR = LINE_SENSOR_DATA_REGISTER;
    result = i2c_wait_sr1(I2C_SR1_BTF);
    if (result != LINE_SENSOR_OK) goto fail;

    *failed_stage = LINE_SENSOR_STAGE_STOP_WRITE;
    I2C1_CR1 |= I2C_CR1_STOP;
    result = i2c_wait_cr1_clear(I2C_CR1_STOP);
    if (result != LINE_SENSOR_OK) goto fail;
    result = i2c_wait_bus_idle();
    if (result != LINE_SENSOR_OK) goto fail;

    /* 中文注释：模块单字节读取流程要求写寄存器后等待约 10ms。 */
    board_delay_ms(10U);

    *failed_stage = LINE_SENSOR_STAGE_START_READ;
    result = i2c_start();
    if (result != LINE_SENSOR_OK) goto fail;

    *failed_stage = LINE_SENSOR_STAGE_ADDRESS_READ;
    I2C1_DR = (uint32_t)((LINE_SENSOR_ADDRESS << 1) | 1U);
    result = i2c_wait_sr1(I2C_SR1_ADDR);
    if (result != LINE_SENSOR_OK) goto fail;

    /* 中文注释：单字节接收先关闭 ACK，再清 ADDR 并发出 STOP。 */
    I2C1_CR1 &= ~I2C_CR1_ACK;
    i2c_clear_address();
    I2C1_CR1 |= I2C_CR1_STOP;

    *failed_stage = LINE_SENSOR_STAGE_DATA_READ;
    result = i2c_wait_sr1(I2C_SR1_RXNE);
    if (result != LINE_SENSOR_OK) goto fail;
    *raw = (uint8_t)(I2C1_DR & 0xFFU);

    *failed_stage = LINE_SENSOR_STAGE_STOP_READ;
    result = i2c_wait_cr1_clear(I2C_CR1_STOP);
    I2C1_CR1 |= I2C_CR1_ACK;
    if (result != LINE_SENSOR_OK) goto fail;
    return LINE_SENSOR_OK;

fail:
    i2c_abort_transaction();
    return result;
}

const char *line_sensor_result_name(LineSensorResult result)
{
    switch (result) {
    case LINE_SENSOR_OK: return "OK";
    case LINE_SENSOR_NACK: return "NACK";
    case LINE_SENSOR_TIMEOUT: return "TIMEOUT";
    case LINE_SENSOR_BUS_ERROR: return "BUS_ERROR";
    case LINE_SENSOR_BUS_BUSY: return "BUS_BUSY";
    default: return "UNKNOWN";
    }
}

const char *line_sensor_stage_name(LineSensorStage stage)
{
    switch (stage) {
    case LINE_SENSOR_STAGE_IDLE: return "BUS_IDLE";
    case LINE_SENSOR_STAGE_START_WRITE: return "START_W";
    case LINE_SENSOR_STAGE_ADDRESS_WRITE: return "ADDR_W";
    case LINE_SENSOR_STAGE_REGISTER_WRITE: return "REG_W";
    case LINE_SENSOR_STAGE_STOP_WRITE: return "STOP_W";
    case LINE_SENSOR_STAGE_START_READ: return "START_R";
    case LINE_SENSOR_STAGE_ADDRESS_READ: return "ADDR_R";
    case LINE_SENSOR_STAGE_DATA_READ: return "DATA_R";
    case LINE_SENSOR_STAGE_STOP_READ: return "STOP_R";
    default: return "UNKNOWN";
    }
}

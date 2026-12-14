/* Software I2C adapted from ros-driver-board-fw/Source/BSP/bsp_qmi8658.c. */
#include "bsp_imu_i2c.h"
#include "main.h"
#define CYCLE_COUNTER (*(volatile uint32_t *)0xE0001004u)
#define CYCLE_CONTROL (*(volatile uint32_t *)0xE0001000u)

bool IMU_I2C_Init(void)
{
    GPIO_InitTypeDef gpio = {0};
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    CYCLE_COUNTER = 0;
    CYCLE_CONTROL |= 1u;
    __HAL_RCC_GPIOB_CLK_ENABLE();
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_13 | GPIO_PIN_14, GPIO_PIN_SET);
    gpio.Pin = GPIO_PIN_13 | GPIO_PIN_14;
    gpio.Mode = GPIO_MODE_OUTPUT_OD;
    gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOB, &gpio);
    HAL_Delay(10);
    return IMU_I2C_Recover();
}

void IMU_DelayUs(uint32_t us)
{
    uint32_t start = CYCLE_COUNTER;
    uint32_t cycles = (SystemCoreClock / 1000000u) * us;
    while ((uint32_t)(CYCLE_COUNTER - start) < cycles) { }
}

static void i2c_pause(void)
{
    uint32_t start = CYCLE_COUNTER;
    while ((uint32_t)(CYCLE_COUNTER - start) < SystemCoreClock / 200000u) { }
}

static void scl(bool high)
{
    GPIOB->BSRR = high ? GPIO_PIN_13 : (uint32_t)GPIO_PIN_13 << 16;
    i2c_pause();
}

static void sda(bool high)
{
    GPIOB->BSRR = high ? GPIO_PIN_14 : (uint32_t)GPIO_PIN_14 << 16;
    i2c_pause();
}

static bool scl_high(void)
{
    uint32_t start;
    scl(true);
    start = CYCLE_COUNTER;
    while (!(GPIOB->IDR & GPIO_PIN_13)) {
        if ((uint32_t)(CYCLE_COUNTER - start) > SystemCoreClock / 1000u) return false;
    }
    return true;
}

/* MCU reset does not reset the sensors. Complete an interrupted read before
 * probing the bus: release SDA, clock at most nine bits, then issue STOP. */
bool IMU_I2C_Recover(void)
{
    uint8_t pulse;
    sda(true);
    if (!scl_high()) return false;
    for (pulse = 0; pulse < 9u && !(GPIOB->IDR & GPIO_PIN_14); ++pulse) {
        scl(false);
        if (!scl_high()) return false;
    }
    scl(false);
    sda(false);
    if (!scl_high()) { sda(true); return false; }
    sda(true);
    return (GPIOB->IDR & GPIO_PIN_14) != 0u;
}

static bool i2c_start(void)
{
    sda(true);
    if (!scl_high()) return false;
    if (!(GPIOB->IDR & GPIO_PIN_14) && !IMU_I2C_Recover()) return false;
    sda(false);
    scl(false);
    return true;
}

static void i2c_stop(void)
{
    scl(false);
    sda(false);
    (void)scl_high();
    sda(true);
}

static bool i2c_byte(uint8_t value)
{
    uint8_t bit;
    for (bit = 0; bit < 8; ++bit) {
        sda((value & 0x80u) != 0u);
        if (!scl_high()) return false;
        scl(false);
        value <<= 1;
    }
    sda(true);
    if (!scl_high()) return false;
    bit = (GPIOB->IDR & GPIO_PIN_14) ? 1u : 0u;
    scl(false);
    return bit == 0u;
}

static bool i2c_receive(bool ack, uint8_t *value)
{
    uint8_t bit;
    *value = 0;
    sda(true);
    for (bit = 0; bit < 8; ++bit) {
        if (!scl_high()) return false;
        *value = (uint8_t)((*value << 1) | ((GPIOB->IDR & GPIO_PIN_14) ? 1u : 0u));
        scl(false);
    }
    sda(!ack);
    if (!scl_high()) return false;
    scl(false);
    sda(true);
    return true;
}

bool IMU_I2C_Write(uint8_t addr, uint8_t reg, uint8_t value)
{
    bool ok;
    ok = i2c_start() && i2c_byte((uint8_t)(addr << 1)) && i2c_byte(reg) && i2c_byte(value);
    i2c_stop();
    return ok;
}

bool IMU_I2C_Read(uint8_t addr, uint8_t reg, uint8_t *bytes, uint8_t length)
{
    uint8_t i;
    bool ok;
    ok = i2c_start() && i2c_byte((uint8_t)(addr << 1)) && i2c_byte(reg);
    if (ok) {
        ok = i2c_start() && i2c_byte((uint8_t)((addr << 1) | 1u));
    }
    for (i = 0; ok && i < length; ++i) ok = i2c_receive(i + 1u < length, &bytes[i]);
    i2c_stop();
    return ok;
}


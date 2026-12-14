#include "bsp_qmc5883p.h"
#include "bsp_imu_i2c.h"
#include "main.h"
#include <stdbool.h>

static uint8_t address;
static bool ready;

ImuResult QMC5883P_Init(void)
{
    uint8_t id, value;
    ready = false;
    address = 0;
    /* Both addresses follow the supplied board firmware; require the P ID. */
    if (IMU_I2C_Read(0x2Cu, 0, &id, 1) && id == 0x80u) address = 0x2Cu;
    else if (IMU_I2C_Read(0x0Du, 0, &id, 1) && id == 0x80u) address = 0x0Du;
    else return IMU_NOT_FOUND;
    if (!IMU_I2C_Write(address, 0x0Du, 0x40u)) return IMU_CONFIG_ERROR;
    HAL_Delay(10);
    if (!IMU_I2C_Write(address, 0x29u, 0x06u)) return IMU_CONFIG_ERROR;
    HAL_Delay(10);
    if (!IMU_I2C_Write(address, 0x0Bu, 0x08u) || /* +/-8G, 3750 LSB/G */
        !IMU_I2C_Write(address, 0x0Au, 0xC9u) || /* normal mode, 100Hz */
        !IMU_I2C_Read(address, 0x0Bu, &value, 1) || value != 0x08u ||
        !IMU_I2C_Read(address, 0x0Au, &value, 1) || value != 0xC9u)
        return IMU_CONFIG_ERROR;
    HAL_Delay(20);
    ready = true;
    return IMU_OK;
}

ImuResult QMC5883P_Read(QmcSample *sample)
{
    uint8_t status, bytes[6], axis;
    bool saturated = false;
    QmcSample next = {0};
    if (!ready) return IMU_NOT_FOUND;
    if (!IMU_I2C_Read(address, 0x09u, &status, 1)) return IMU_IO_ERROR;
    if (!(status & 1u)) return IMU_NO_DATA;
    if (!IMU_I2C_Read(address, 0x01u, bytes, 6)) return IMU_IO_ERROR;
    for (axis = 0; axis < 3; ++axis) {
        next.raw[axis] = IMU_LE16(bytes + 2 * axis);
        if (next.raw[axis] >= 32760 || next.raw[axis] <= -32760) saturated = true;
        next.mag_ut[axis] = (axis == 0 ? 1.0f : -1.0f) * next.raw[axis] * (100.0f / 3750.0f);
    }
    /* status bit 1 = overflow. Consume the data, but do not publish it. */
    if ((status & 2u) || saturated) return IMU_OVERFLOW;
    next.tick_ms = HAL_GetTick();
    *sample = next;
    return IMU_OK;
}

uint8_t QMC5883P_Address(void) { return address; }

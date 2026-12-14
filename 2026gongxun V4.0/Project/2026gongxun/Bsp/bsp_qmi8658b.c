/* Register sequence/synchronous acquisition adapted from the supplied firmware.
 * Standalone HAL version: no FreeRTOS, Fusion, Flash, or ROS protocol. */
#include "bsp_qmi8658b.h"
#include "bsp_imu_i2c.h"
#include "main.h"
#include <stdbool.h>
#include <string.h>

static uint8_t address;
static bool ready;
static float gyro_bias[3]; /* body coordinates, dps */

static bool disable_ahb_gating(void)
{
    uint8_t retry, poll, status;
    bool done, ack;
    if (!IMU_I2C_Write(address, 0x09u, 0xC0u) ||
        !IMU_I2C_Write(address, 0x0Bu, 0x01u)) return false;
    for (retry = 0; retry < 3; ++retry) {
        done = ack = false;
        if (!IMU_I2C_Write(address, 0x0Au, 0x12u)) continue;
        for (poll = 0; poll < 20; ++poll) {
            if (!IMU_I2C_Read(address, 0x2Du, &status, 1)) break;
            if (status & 0x80u) { done = true; break; }
            HAL_Delay(1);
        }
        if (!IMU_I2C_Write(address, 0x0Au, 0)) continue;
        for (poll = 0; poll < 20; ++poll) {
            if (!IMU_I2C_Read(address, 0x2Du, &status, 1)) break;
            if (!(status & 0x80u)) { ack = true; break; }
            HAL_Delay(1);
        }
        if (done && ack) return true;
    }
    return false;
}

static void release_sample(void)
{
    uint8_t discard;
    if (!IMU_I2C_Read(address, 0x40u, &discard, 1)) {
        (void)IMU_I2C_Recover();
        (void)IMU_I2C_Read(address, 0x40u, &discard, 1);
    }
}

static ImuResult read_frame(uint8_t bytes[14])
{
    uint8_t status, poll;
    if (!ready) return IMU_NOT_FOUND;
    if (!IMU_I2C_Read(address, 0x2Du, &status, 1)) goto failed;
    if (!(status & 1u)) {
        if (status & 2u) { release_sample(); return IMU_IO_ERROR; }
        return IMU_NO_DATA;
    }
    IMU_DelayUs(12);
    for (poll = 0; !(status & 2u) && poll < 3; ++poll) {
        if (!IMU_I2C_Read(address, 0x2Du, &status, 1)) goto failed;
    }
    /* Reading the WHOLE TEMP_L..GZ_H frame releases the locked sample. */
    if (!(status & 2u) || !IMU_I2C_Read(address, 0x33u, bytes, 14)) goto failed;
    return IMU_OK;
failed:
    release_sample();
    return IMU_IO_ERROR;
}

ImuResult QMI8658B_Init(void)
{
    uint8_t id, value;
    address = 0;
    ready = false;
    memset(gyro_bias, 0, sizeof(gyro_bias));
    if (IMU_I2C_Read(0x6Bu, 0, &id, 1) && id == 0x05u) address = 0x6Bu;
    else if (IMU_I2C_Read(0x6Au, 0, &id, 1) && id == 0x05u) address = 0x6Au;
    else return IMU_NOT_FOUND;
    if (!IMU_I2C_Write(address, 0x08u, 0x00u) || /* disable AG */
        !IMU_I2C_Write(address, 0x02u, 0x40u) || /* auto-increment */
        !IMU_I2C_Write(address, 0x03u, 0x06u) || /* +/-2g, 125Hz */
        !IMU_I2C_Write(address, 0x04u, 0x66u) || /* +/-1024dps, 125Hz */
        !IMU_I2C_Write(address, 0x06u, 0x77u) || /* AG LPF mode 3 */
        !IMU_I2C_Read(address, 0x06u, &value, 1) || value != 0x77u ||
        !disable_ahb_gating() ||
        !IMU_I2C_Write(address, 0x08u, 0x83u) || /* sync + AG */
        !IMU_I2C_Read(address, 0x08u, &value, 1) || value != 0x83u)
        return IMU_CONFIG_ERROR;
    HAL_Delay(100);
    ready = true;
    return IMU_OK;
}

ImuResult QMI8658B_Read(QmiSample *sample)
{
    uint8_t bytes[14], axis;
    QmiSample next = {0};
    ImuResult result = read_frame(bytes);
    if (result != IMU_OK) return result; /* retain caller's last good sample */
    next.temperature_raw = IMU_LE16(bytes);
    next.temperature_c = (float)next.temperature_raw / 256.0f;
    for (axis = 0; axis < 3; ++axis) {
        const float sign = axis == 0 ? 1.0f : -1.0f;
        next.accel_raw[axis] = IMU_LE16(bytes + 2 + 2 * axis);
        next.gyro_raw[axis] = IMU_LE16(bytes + 8 + 2 * axis);
        next.accel_g[axis] = sign * (float)next.accel_raw[axis] / 16384.0f;
        next.gyro_dps[axis] = sign * (float)next.gyro_raw[axis] / 32.0f - gyro_bias[axis];
    }
    next.tick_ms = HAL_GetTick();
    *sample = next;
    return IMU_OK;
}

ImuResult QMI8658B_CalibrateGyro(void)
{
    const uint32_t start = HAL_GetTick();
    uint16_t count = 0;
    float sum[3] = {0};
    ImuResult result = IMU_NO_DATA;
    uint8_t axis;
    QmiSample s;
    memset(gyro_bias, 0, sizeof(gyro_bias));
    if (!ready) return IMU_NOT_FOUND;
    /* Drain startup frames for 1 s, then average the next 2 s of valid data. */
    while ((uint32_t)(HAL_GetTick() - start) < 3000u) {
        HAL_Delay(10);
        result = QMI8658B_Read(&s);
        if (result != IMU_OK) continue;
        if ((uint32_t)(s.tick_ms - start) < 1000u) continue;
        ++count;
        for (axis = 0; axis < 3; ++axis)
            sum[axis] += s.gyro_dps[axis];
    }
    if (!count) return result;
    for (axis = 0; axis < 3; ++axis)
        gyro_bias[axis] = sum[axis] / count;
    return IMU_OK;
}

uint8_t QMI8658B_Address(void) { return address; }
void QMI8658B_GetGyroBias(float bias[3]) { memcpy(bias, gyro_bias, sizeof(gyro_bias)); }

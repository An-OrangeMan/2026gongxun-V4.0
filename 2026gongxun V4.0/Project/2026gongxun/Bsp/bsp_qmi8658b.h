#ifndef BSP_QMI8658B_H
#define BSP_QMI8658B_H
#include "imu_types.h"
typedef struct {
    int16_t accel_raw[3], gyro_raw[3], temperature_raw;
    float accel_g[3], gyro_dps[3], temperature_c;
    uint32_t tick_ms;
} QmiSample;
ImuResult QMI8658B_Init(void);
ImuResult QMI8658B_Read(QmiSample *sample);
/* Startup estimate only. With no samples the bias stays zero. */
ImuResult QMI8658B_CalibrateGyro(void);
uint8_t QMI8658B_Address(void);
void QMI8658B_GetGyroBias(float bias[3]);
#endif

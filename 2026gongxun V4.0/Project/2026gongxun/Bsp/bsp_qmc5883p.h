#ifndef BSP_QMC5883P_H
#define BSP_QMC5883P_H
#include "imu_types.h"
typedef struct {
    int16_t raw[3];
    float mag_ut[3]; /* body axes; uncalibrated */
    uint32_t tick_ms;
} QmcSample;
ImuResult QMC5883P_Init(void);
ImuResult QMC5883P_Read(QmcSample *sample);
uint8_t QMC5883P_Address(void);
#endif

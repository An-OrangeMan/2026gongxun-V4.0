#ifndef BSP_IMU_I2C_H
#define BSP_IMU_I2C_H
#include <stdbool.h>
#include <stdint.h>
/* All slave addresses are 7-bit; PB13=SCL, PB14=SDA, external 3.3V pull-ups. */
bool IMU_I2C_Init(void);
bool IMU_I2C_Recover(void);
bool IMU_I2C_Write(uint8_t addr, uint8_t reg, uint8_t value);
bool IMU_I2C_Read(uint8_t addr, uint8_t reg, uint8_t *bytes, uint8_t length);
void IMU_DelayUs(uint32_t us);
#endif

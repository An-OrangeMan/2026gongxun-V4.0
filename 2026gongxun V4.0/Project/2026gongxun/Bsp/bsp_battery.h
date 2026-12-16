#ifndef BSP_BATTERY_H
#define BSP_BATTERY_H
#include <stdint.h>

/* Millivolts. Tune thresholds for the installed pack under load. */
#define BATTERY_WARNING_MV 10800U
#define BATTERY_CRITICAL_MV 10500U
#define BATTERY_HYSTERESIS_MV 300U
#define BATTERY_FULL_SCALE_MV 13300U
#define BATTERY_CONFIRM_MS 2000U

typedef enum {
    BATTERY_STARTING, BATTERY_NORMAL, BATTERY_WARNING,
    BATTERY_CRITICAL, BATTERY_FAULT
} BatteryState_t;

void Battery_Init(void);
void Battery_Handle(void);
/* Last good readings. Check state before using them. */
uint16_t Battery_GetVoltage_mV(void);
uint16_t Battery_GetRawADC(void);
BatteryState_t Battery_GetState(void);
#endif

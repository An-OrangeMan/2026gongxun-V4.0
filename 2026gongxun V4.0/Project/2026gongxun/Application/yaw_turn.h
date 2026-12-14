#ifndef YAW_TURN_H
#define YAW_TURN_H

#include <stdint.h>

/* Flags in byte 3 of the existing 0x81 heartbeat. */
#define NAV_FLAG_IMU_READY  0x08u
#define NAV_FLAG_TURNING    0x10u
#define NAV_FLAG_TURN_DONE  0x20u
#define NAV_FLAG_TURN_ERROR 0x40u

/* Keil Watch: unwrapped degrees from the first calibrated sample, CCW positive. */
extern volatile float yaw_angle;

void Yaw_Init(void);
uint8_t Yaw_Flags(void);
void Yaw_Diagnostic(uint8_t *reason, uint8_t *address);
void Yaw_Cancel(void);
/* Chassis task only. A nonzero request starts a relative turn, in 0.1 degrees. */
uint8_t Yaw_TurnStep(int16_t request, int16_t *wz_mrad_s);

#endif

#ifndef __SERVO_H__
#define __SERVO_H__

#include "tim.h"


#define GRIPPER_RC_CHANNEL    1
#define GRIPPER_RC_THRESHOLD  200

#define GRIPPER_OPEN_ANGLE 180
#define GRIPPER_CLOSE_ANGLE 80//90
#define GRIPPER_INVERT        1

#define SERVO_NUM 1
#define GRIPPER_SETTLE_MS 360U

#define SERVO1_IDX       0

#define SERVO_TASK_TIMEOUT   20     


extern volatile uint8_t servo_target[SERVO_NUM];
extern volatile uint8_t servo_now[SERVO_NUM];

void Servo_Init(void);
void Servo_SetAngle(uint8_t idx, uint8_t angle);
void Servo_task(void const *argument);

#endif

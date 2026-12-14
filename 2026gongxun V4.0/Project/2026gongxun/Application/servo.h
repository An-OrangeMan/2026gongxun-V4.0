#ifndef __SERVO_H__
#define __SERVO_H__

#include "tim.h"


#define GRIPPER_RC_CHANNEL    1
#define GRIPPER_RC_THRESHOLD  200

#define GRIPPER_OPEN_ANGLE    90
#define GRIPPER_CLOSE_ANGLE   30
#define GRIPPER_INVERT        1
#define GRIPPER_MIRROR        1        

#define SERVO_NUM        2
#define SERVO_MAX_ANGLE  180

#define SERVO1_IDX       0
#define SERVO2_IDX       1

#define SERVO_TASK_TIMEOUT   20     
#define SERVO_STEP_DEG       5      


extern volatile uint8_t servo_target[SERVO_NUM];
extern volatile uint8_t servo_now[SERVO_NUM];

void Servo_Init(void);
void Servo_SetAngle(uint8_t idx, uint8_t angle);
void Servo_task(void const *argument);

#endif

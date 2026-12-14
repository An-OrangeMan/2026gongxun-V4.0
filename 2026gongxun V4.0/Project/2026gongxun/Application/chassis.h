#ifndef _CHASSIS_H
#define _CHASSIS_H

#include "struct_typedef.h"
#include "main.h"
#include "pid.h"
#include "control.h"
#include <string.h>
#include <math.h>
#include "cmsis_os.h"

//电机参数
#define MOTOR_GEAR_RATIO        30.0f    	//减速比
#define MOTOR_ENCODER_PPR       11.0f			//编码器线数
#define MOTOR_NOLOAD_RPM        320.0f    //空载转速
#define WHEEL_DIAMETER_M        0.048f
#define SPEED_LOOP_BASE_HZ      1000.0f
#define SPEED_PID_DECIMATION    10u
#define SPEED_LOOP_HZ           (SPEED_LOOP_BASE_HZ / SPEED_PID_DECIMATION)
#define ENCODER_MULT            4.0f
#define ENC_COUNTS_PER_REV      (MOTOR_ENCODER_PPR * MOTOR_GEAR_RATIO * ENCODER_MULT)
#define SPEED_MAX_CNT           (ENC_COUNTS_PER_REV * MOTOR_NOLOAD_RPM / 60.0f / SPEED_LOOP_HZ)
#define WHEEL_MAX_V_MPS         (3.14159265f * WHEEL_DIAMETER_M * MOTOR_NOLOAD_RPM / 60.0f)

#define SPEED_KP                270.0f
#define SPEED_KI                0.0f
#define SPEED_KD                5.0f
#define SPEED_MAX_OUT           ((fp32)PWM_MAX)
#define SPEED_MAX_IOUT          ((fp32)PWM_MAX * 0.40f)
#define CHASSIS_MAX_SPEED       SPEED_MAX_CNT


#define CHASSIS_TASK_TIMEOUT    5        
#define CHASSIS_RC_RANGE        660.0f    
#define CHASSIS_SPEED_MAX       ((fp32)PWM_MAX)  //呃呃这不是底盘最大限数别乱动啊，不想改了
#define CHASSIS_X_CHANNEL     	3
#define CHASSIS_Y_CHANNEL     	2
#define CHASSIS_Z_CHANNEL     	0
#define CHASSIS_SIN30           (0.5f)
#define CHASSIS_COS30           (0.8660254f)   

#define CNT_TO_MM_S   (SPEED_LOOP_HZ * 3.14159265f * WHEEL_DIAMETER_M * 1000.0f / ENC_COUNTS_PER_REV)

#define CHASSIS_WHEEL_R_MM      80.0f


void Chassis_task(void const *argument);

void chassis_move_decomposition(fp32 rate[MOTOR_NUM], fp32 vx, fp32 vy, fp32 wz);

#endif

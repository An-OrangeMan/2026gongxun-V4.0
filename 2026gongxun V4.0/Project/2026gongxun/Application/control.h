#ifndef __CONTROL_H
#define __CONTROL_H

#include "tim.h"
#include "pid.h"

#define MOTOR_NUM   3

/* TB6612 双输入 PWM（IN1/IN2），PWMA/PWMB 接高。
 * 正转：IN1=PWM, IN2=0；反转：IN1=0, IN2=PWM；刹车：IN1=IN2=0 */
#define PWM_MAX     3599    /* TIM1/TIM8 ARR=3599, duty 0~3599 */

/* 电机物理参数、速度环 PID 增益、控制周期都在 chassis.h 里，
 * 换电机只改 chassis.h 顶部那一段。 */

typedef struct
{
    pid_type_def speed_pid;   /* pid.c 的速度环 */
    int16_t cur_speed;        /* 实测速度（编码器计数/周期） */
    int16_t target;           /* 目标速度（编码器计数/周期） */
    int16_t out;              /* PID 输出（PWM 占空比） */
} motor_t;

extern motor_t motor[MOTOR_NUM];
/* 底盘任务写目标速度，速度环读（int16 在 Cortex-M3 上原子访问） */
extern volatile int16_t motor_speed_set[MOTOR_NUM];
extern volatile uint8_t motor_enabled;

void DC_Motor_Init(void);
/* 失能时立即清 PWM、轮速目标及速度 PID，速度环不再驱动电机。 */
void Motor_SetEnabled(uint8_t enabled);
void Set_Pwm(const int16_t pwms[MOTOR_NUM]);
void Speed_Control_Loop(void);   /* 1kHz 周期调用 */

/* 临时调试用：三路编码器累计计数，符号 = 该轮实际转向。
 * 核对完编码器方向后删除（含 .c 里的定义与累加） */
extern volatile int32_t enc_dbg[MOTOR_NUM];

#endif

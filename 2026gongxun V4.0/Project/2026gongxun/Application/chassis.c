#include "chassis.h"
#include "control.h"
#include "remote_control.h"
#include "navigation.h"



#define CHASSIS_FULL_MM_S   ((fp32)(SPEED_MAX_CNT) * (fp32)(CNT_TO_MM_S))


void chassis_move_decomposition(fp32 rate[MOTOR_NUM], fp32 vx, fp32 vy, fp32 wz)
{
    rate[0] = -vx * CHASSIS_SIN30 + vy * CHASSIS_COS30 - wz;
    rate[1] =  vx                                     - wz;
    rate[2] = -vx * CHASSIS_SIN30 - vy * CHASSIS_COS30 - wz;
}


void Chassis_task(void const *argument)
{
    nav_cmd_t cmd;
    fp32 vx, vy, wz;           
    fp32 rate[MOTOR_NUM];
    fp32 max_rate, scale;
    uint8_t use_link;

    (void)argument;

		while(1)
    {

        use_link = Nav_GetCmd(&cmd);

        if (use_link)
        {
            fp32 s = (fp32)CHASSIS_SPEED_MAX / CHASSIS_FULL_MM_S;

            vy =  (fp32)cmd.vx * s;                                    
            vx =  (fp32)cmd.vy * s;
            wz =  ((fp32)cmd.wz * 0.001f) * CHASSIS_WHEEL_R_MM * s;     
        }
#ifdef USE_DR16_REMOTE
        else if (!RC_is_lost())
        {
            const RC_ctrl_t *rc = get_remote_control_point();
            vx =  (fp32)rc->rc.ch[CHASSIS_Y_CHANNEL]  / CHASSIS_RC_RANGE * CHASSIS_SPEED_MAX;
            vy =  (fp32)rc->rc.ch[CHASSIS_X_CHANNEL]  / CHASSIS_RC_RANGE * CHASSIS_SPEED_MAX;
            wz = -(fp32)rc->rc.ch[CHASSIS_Z_CHANNEL]  / CHASSIS_RC_RANGE * CHASSIS_SPEED_MAX;
        }
#endif
        else
        {
            Motor_SetEnabled(0);
            Nav_SendStatus(NAV_FLAG_TIMEOUT);
            vTaskDelay(CHASSIS_TASK_TIMEOUT);
            continue;
        }

        chassis_move_decomposition(rate, vx, vy, wz);

        max_rate = 0.0f;
        for (int i = 0; i < MOTOR_NUM; i++)
        {
            fp32 a = fabsf(rate[i]);
            if (a > max_rate) max_rate = a;
        }
        if (max_rate > CHASSIS_SPEED_MAX)
        {
            scale = CHASSIS_SPEED_MAX / max_rate;
            for (int i = 0; i < MOTOR_NUM; i++) rate[i] *= scale;
        }

        for (int i = 0; i < MOTOR_NUM; i++)
        {
            motor_speed_set[i] = (int16_t)(rate[i] / CHASSIS_SPEED_MAX * SPEED_MAX_CNT);
        }

        Motor_SetEnabled(1);

        Nav_SendStatus(use_link ? 0u : NAV_FLAG_RC);

        vTaskDelay(CHASSIS_TASK_TIMEOUT);
    }
}

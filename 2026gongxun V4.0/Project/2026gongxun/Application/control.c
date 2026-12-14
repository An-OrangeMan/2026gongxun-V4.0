#include "control.h"
#include "chassis.h"
#include "bsp_motor.h"
#include "yaw_turn.h"

motor_t motor[MOTOR_NUM];
volatile int16_t motor_speed_set[MOTOR_NUM] = {0, 0, 0};
volatile uint8_t motor_enabled = 0;
volatile int32_t enc_dbg[MOTOR_NUM] = {0, 0, 0};


static void set_motor_pwm(TIM_HandleTypeDef *htim, uint32_t ch_in1, uint32_t ch_in2, int16_t pwm)
{
    int16_t duty = pwm;
    if (duty >  PWM_MAX) duty =  PWM_MAX;
    if (duty < -PWM_MAX) duty = -PWM_MAX;

    if (duty > 0)
    {
        __HAL_TIM_SET_COMPARE(htim, ch_in1, (uint32_t)duty);
        __HAL_TIM_SET_COMPARE(htim, ch_in2, 0);
    }
    else if (duty < 0)
    {
        __HAL_TIM_SET_COMPARE(htim, ch_in1, 0);
        __HAL_TIM_SET_COMPARE(htim, ch_in2, (uint32_t)(-duty));
    }
    else
    {
        __HAL_TIM_SET_COMPARE(htim, ch_in1, 0);
        __HAL_TIM_SET_COMPARE(htim, ch_in2, 0);
    }
}

static int16_t enc_read_delta(uint8_t id)
{
    int16_t v = 0;
    switch (id)
    {
    case 0: v = (int16_t)TIM2->CNT;  TIM2->CNT = 0; break;  
    case 1: v = -(int16_t)TIM4->CNT; TIM4->CNT = 0; break;  
    case 2: v = (int16_t)TIM5->CNT;  TIM5->CNT = 0; break;  
    default: break;
    }
    return v;
}

void Set_Pwm(const int16_t pwms[MOTOR_NUM])
{
    
    set_motor_pwm(&htim8, TIM_CHANNEL_1, TIM_CHANNEL_2, -pwms[0]);
    set_motor_pwm(&htim8, TIM_CHANNEL_3, TIM_CHANNEL_4, -pwms[1]);
    set_motor_pwm(&htim1, TIM_CHANNEL_4, TIM_CHANNEL_1, -pwms[2]);
}

void Motor_SetEnabled(uint8_t enabled)
{
    uint32_t mask = __get_PRIMASK();
    const int16_t zero[MOTOR_NUM] = {0, 0, 0};
    __disable_irq();
    motor_enabled = enabled != 0;
    if (!motor_enabled)
    {
        for (int i = 0; i < MOTOR_NUM; i++)
        {
            motor_speed_set[i] = 0;
            motor[i].target = 0;
            motor[i].out = 0;
            PID_clear(&motor[i].speed_pid);
        }
        Set_Pwm(zero);
    }
    __set_PRIMASK(mask);
}

void DC_Motor_Init(void)
{
    fp32 pid_param[3] = {SPEED_KP, SPEED_KI, SPEED_KD};
    motor_enabled = 0;
    HAL_TIM_PWM_Start(&htim8, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&htim8, TIM_CHANNEL_2);
    HAL_TIM_PWM_Start(&htim8, TIM_CHANNEL_3);
    HAL_TIM_PWM_Start(&htim8, TIM_CHANNEL_4);
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_4);
    HAL_TIMEx_PWMN_Start(&htim1, TIM_CHANNEL_2);
    HAL_TIMEx_PWMN_Start(&htim1, TIM_CHANNEL_3);

    HAL_TIM_Encoder_Start(&htim2, TIM_CHANNEL_1 | TIM_CHANNEL_2);
    HAL_TIM_Encoder_Start(&htim4, TIM_CHANNEL_1 | TIM_CHANNEL_2);
    HAL_TIM_Encoder_Start(&htim5, TIM_CHANNEL_1 | TIM_CHANNEL_2);

    for (int i = 0; i < MOTOR_NUM; i++)
    {
        PID_init(&motor[i].speed_pid, PID_POSITION, pid_param, SPEED_MAX_OUT, SPEED_MAX_IOUT);
    }

    {
        int16_t zero[MOTOR_NUM] = {0, 0, 0};
        Set_Pwm(zero);
    }
}


void Speed_Control_Loop(void)
{
    static int32_t enc_acc[MOTOR_NUM] = {0};
    static uint8_t tick = 0;
    int16_t pwm[MOTOR_NUM];

    for (int i = 0; i < MOTOR_NUM; i++)
    {
        int16_t d = enc_read_delta(i);
        enc_acc[i] += d;
        enc_dbg[i] += d;                 
    }

    if (++tick < SPEED_PID_DECIMATION)
    {
        return;
    }
    tick = 0;

    /* 实测轮速：不管电机使能与否都要更新 —— 里程计要用，
     * 这样电机断使能时手推车也能算里程。 */
    for (int i = 0; i < MOTOR_NUM; i++)
    {
        motor[i].cur_speed = (int16_t)enc_acc[i];
        enc_acc[i] = 0;
    }

    if (!motor_enabled)
    {
        for (int i = 0; i < MOTOR_NUM; i++)
        {
            motor[i].target = 0;
            motor[i].out    = 0;
            pwm[i]          = 0;
        }
        Set_Pwm(pwm);
        return;
    }

    const uint8_t turning = Yaw_Flags() & NAV_FLAG_TURNING;
    for (int i = 0; i < MOTOR_NUM; i++)
    {
        motor[i].target = motor_speed_set[i];

        if (motor[i].target == 0)
        {
            PID_clear(&motor[i].speed_pid);
            motor[i].out = 0;
        }
        else
        {
            motor[i].out = (int16_t)PID_calc(&motor[i].speed_pid,(fp32)motor[i].cur_speed,(fp32)motor[i].target);
            /* Add the BSP dead-band offset only to stationary wheels in a 0x05 turn. */
            if (turning && motor[i].cur_speed == 0)
                motor[i].out += motor[i].target > 0 ? MOTOR_IGNORE_PULSE : -MOTOR_IGNORE_PULSE;
        }
        pwm[i] = motor[i].out;
    }

    Set_Pwm(pwm);
}

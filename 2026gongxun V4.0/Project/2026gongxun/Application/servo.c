#include "servo.h"
#include "bsp_pwmServo.h"
#include "remote_control.h"
#include "navigation.h"
#include "cmsis_os.h"


volatile uint8_t servo_target[SERVO_NUM] = {90, 90};   
volatile uint8_t servo_now[SERVO_NUM]    = {90, 90};   

void Servo_Init(void)
{
    PwmServo_Init();

    for (uint8_t i = 0; i < SERVO_NUM; i++)
    {
        Servo_SetAngle(i, servo_now[i]);
    }

    HAL_TIM_Base_Start_IT(&htim7);
}


void Servo_SetAngle(uint8_t idx, uint8_t angle)
{
    if (idx >= SERVO_NUM)
        return;

    if (angle > SERVO_MAX_ANGLE)
        angle = SERVO_MAX_ANGLE;

    PwmServo_Set_Angle(idx, angle);
}


static void gripper_apply(uint8_t close)
{
    servo_target[0] = close ? GRIPPER_CLOSE_ANGLE : GRIPPER_OPEN_ANGLE;

#if GRIPPER_MIRROR
    servo_target[1] = (uint8_t)(SERVO_MAX_ANGLE - servo_target[0]);
#else
    servo_target[1] = servo_target[0];
#endif
}



static void Gripper_Update(void)
{
    uint8_t close;


    if (Nav_GetGrip(&close))
    {
        gripper_apply(close);
        return;
    }


#ifdef USE_DR16_REMOTE
    const RC_ctrl_t *rc = get_remote_control_point();
    if (rc == 0)
        return;

    int16_t stick = rc->rc.ch[GRIPPER_RC_CHANNEL];

#if GRIPPER_INVERT
    stick = -stick;
#endif


    if (stick >= -GRIPPER_RC_THRESHOLD && stick <= GRIPPER_RC_THRESHOLD)
        return;

    gripper_apply((uint8_t)(stick > 0));
#endif
}


void Servo_task(void const *argument)
{
    (void)argument;

    Servo_Init();

    for (;;)
    {
        Gripper_Update();

        for (uint8_t i = 0; i < SERVO_NUM; i++)
        {
            int16_t diff = (int16_t)servo_target[i] - (int16_t)servo_now[i];

            if (diff > SERVO_STEP_DEG)
                diff = SERVO_STEP_DEG;
            else if (diff < -SERVO_STEP_DEG)
                diff = -SERVO_STEP_DEG;

            if (diff != 0)
            {
                servo_now[i] = (uint8_t)((int16_t)servo_now[i] + diff);
                Servo_SetAngle(i, servo_now[i]);
            }
        }

        uint8_t close;
        if (Nav_GetGrip(&close) &&
            servo_now[0] == (close ? GRIPPER_CLOSE_ANGLE : GRIPPER_OPEN_ANGLE) &&
            servo_now[1] == servo_target[1])
            Nav_SetServoFeedback(close ? NAV_FB_CLOSED : NAV_FB_OPEN);
        else
            Nav_SetServoFeedback(0);

        vTaskDelay(SERVO_TASK_TIMEOUT);
    }
}

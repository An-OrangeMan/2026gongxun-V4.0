#include "servo.h"
#include "bsp_pwmServo.h"
#include "remote_control.h"
#include "navigation.h"
#include "cmsis_os.h"


volatile uint8_t servo_target[SERVO_NUM] = {GRIPPER_OPEN_ANGLE};
volatile uint8_t servo_now[SERVO_NUM] = {GRIPPER_OPEN_ANGLE};
static uint32_t command_time;

void Servo_SetAngle(uint8_t idx, uint8_t angle)
{
    if (idx != SERVO1_IDX ||
        (angle != GRIPPER_OPEN_ANGLE && angle != GRIPPER_CLOSE_ANGLE))
        return;
    servo_target[0] = angle;
    PwmServo_Set_Angle(0, angle);
    servo_now[0] = angle; /* Commanded position, no position sensor. */
    command_time = HAL_GetTick();
}

void Servo_Init(void)
{
    PwmServo_Init();
    Servo_SetAngle(0, GRIPPER_OPEN_ANGLE);
    HAL_TIM_Base_Start_IT(&htim7);
}

static void gripper_apply(uint8_t close)
{
    servo_target[0] = close ? GRIPPER_CLOSE_ANGLE : GRIPPER_OPEN_ANGLE;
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
    uint8_t close;
    (void)argument;
    Servo_Init();
    for (;;)
    {
        Gripper_Update();
        if (servo_target[0] != servo_now[0])
            Servo_SetAngle(0, servo_target[0]);

        /* Allow travel time before acknowledging the command. */
        if (Nav_GetGrip(&close) &&
            servo_now[0] == (close ? GRIPPER_CLOSE_ANGLE : GRIPPER_OPEN_ANGLE) &&
            HAL_GetTick() - command_time >= GRIPPER_SETTLE_MS)
            Nav_SetServoFeedback(close ? NAV_FB_CLOSED : NAV_FB_OPEN);
        else
            Nav_SetServoFeedback(0);
        vTaskDelay(SERVO_TASK_TIMEOUT);
    }
}

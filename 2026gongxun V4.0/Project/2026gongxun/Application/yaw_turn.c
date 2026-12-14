#include "yaw_turn.h"
#include "main.h"
#include "bsp_imu_i2c.h"
#include "bsp_qmi8658b.h"
#include "FreeRTOS.h"
#include "task.h"
#include <math.h>

#define SAMPLE_TIMEOUT_MS   70u
#define ANGLE_TOL_DEG       1.0f
#define SETTLE_MS           80u
/* Input in degrees and seconds, output in mrad/s. */
#define YAW_KP              60.0f
#define YAW_KI               8.0f
#define YAW_KD               3.0f
#define TURN_MAX_MRAD_S     600.0f
/* 300 mrad/s gives 2 encoder counts per 10 ms at R=80 mm. Smaller
 * corrections otherwise round down to zero in the wheel controller. */
#define TURN_MIN_MRAD_S     300.0f

volatile float yaw_angle;

static volatile ImuResult init_result;
static volatile uint8_t have_sample;
static volatile float z_rate;
static volatile uint32_t sample_ms;
static volatile uint8_t turn_state;

static void sample_task(void *argument)
{
    QmiSample s;
    float up = 0.0f;
    (void)argument;
    for (;;)
    {
        if (QMI8658B_Read(&s) == IMU_OK)
        {
            if (up == 0.0f)
            {
                up = s.accel_g[2] < 0.0f ? -1.0f : 1.0f;
                init_result = IMU_OK;
            }
            /* Align Z with the upward axis. Clockwise is negative in the protocol. */
            const float rate = up * s.gyro_dps[2];
            const uint32_t dt = s.tick_ms - sample_ms;
            float yaw = yaw_angle;
            if (have_sample && dt <= SAMPLE_TIMEOUT_MS)
                yaw += (z_rate + rate) * 0.0005f * (float)dt;

            /* Publish one coherent sample to the chassis task and Keil Watch. */
            taskENTER_CRITICAL();
            yaw_angle = yaw;
            z_rate = rate;
            sample_ms = s.tick_ms;
            have_sample = 1;
            taskEXIT_CRITICAL();
        }
        vTaskDelay(2);
    }
}

void Yaw_Init(void)
{
    static StaticTask_t task;
    static StackType_t stack[192];
    yaw_angle = 0.0f;
    have_sample = 0;
    turn_state = 0;
    init_result = IMU_I2C_Init() ? QMI8658B_Init() : IMU_BUS_STUCK;
    if (init_result != IMU_OK)
        return;

    /* A missing startup sample is diagnostic only. Keep polling the sensor. */
    init_result = QMI8658B_CalibrateGyro();

    /* Bit-banged I2C must not block the higher priority 1 ms wheel loop. */
    xTaskCreateStatic(sample_task, "imu", 192, NULL, tskIDLE_PRIORITY + 1,
                      stack, &task);
}

uint8_t Yaw_Flags(void)
{
    uint8_t flags = turn_state;
    if (have_sample && HAL_GetTick() - sample_ms <= SAMPLE_TIMEOUT_MS)
        flags |= NAV_FLAG_IMU_READY;
    return flags;
}

/* Called only for a heartbeat with IMU_READY clear. */
void Yaw_Diagnostic(uint8_t *reason, uint8_t *address)
{
    *reason = (uint8_t)(init_result == IMU_OK ? IMU_STALE : init_result);
    *address = QMI8658B_Address();
}

void Yaw_Cancel(void)
{
    turn_state = 0;
}

uint8_t Yaw_TurnStep(int16_t request, int16_t *wz_mrad_s)
{
    static float target, tolerance, integral;
    static uint32_t start_ms, last_ms, moving_ms, limit_ms;
    if (!request && turn_state != NAV_FLAG_TURNING)
        return 0;

    const uint32_t now = HAL_GetTick();
    const uint32_t stamp = sample_ms;
    const float yaw = yaw_angle;
    const float rate = z_rate;
    *wz_mrad_s = 0;
    if (!have_sample || now - stamp > SAMPLE_TIMEOUT_MS)
    {
        turn_state = NAV_FLAG_TURN_ERROR;
        return 0;
    }

    /* Unwrapped yaw preserves the requested direction even for a full turn. */
    if (turn_state != NAV_FLAG_TURNING)
    {
        const float delta = (float)request * 0.1f;
        target = yaw + delta;
        tolerance = fabsf(delta) < 5.0f ? 0.2f * fabsf(delta) : ANGLE_TOL_DEG;
        integral = 0.0f;
        start_ms = last_ms = moving_ms = stamp;
        limit_ms = 2500u + (uint32_t)(75.0f * fabsf(delta));
        turn_state = NAV_FLAG_TURNING;
    }

    if (now - start_ms > limit_ms)
    {
        turn_state = NAV_FLAG_TURN_ERROR;
        return 0;
    }

    const float error = target - yaw;
    const float dt = (float)(stamp - last_ms) * 0.001f;
    last_ms = stamp;
    if (fabsf(error) < tolerance)
    {
        integral = 0.0f;
        if (fabsf(rate) >= 2.0f)
            moving_ms = stamp;
        else if (stamp - moving_ms >= SETTLE_MS)
        {
            turn_state = NAV_FLAG_TURN_DONE;
            return 0;
        }
        return 1;
    }
    moving_ms = stamp;

    /* Use measured angular velocity for D. Freeze I at output saturation. */
    const float command = YAW_KP * error + integral - YAW_KD * rate;
    if (fabsf(command) < TURN_MAX_MRAD_S)
        integral += YAW_KI * error * dt;

    /* Coast when the measured speed would carry us through the target. */
    if (command * error > 0.0f)
    {
        float speed = fabsf(command);
        if (speed > TURN_MAX_MRAD_S) speed = TURN_MAX_MRAD_S;
        if (speed < TURN_MIN_MRAD_S) speed = TURN_MIN_MRAD_S;
        *wz_mrad_s = (int16_t)(error < 0.0f ? -speed : speed);
    }
    return 1;
}

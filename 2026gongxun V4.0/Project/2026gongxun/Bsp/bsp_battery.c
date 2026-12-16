#include "bsp_battery.h"
#include "adc.h"
#include "bsp_beep.h"

#define SAMPLE_MS 20U
#define WINDOW 10U

static volatile BatteryState_t state;
static volatile uint16_t voltage_mv, raw_adc;
static uint16_t samples[WINDOW];
static uint32_t sum, last_sample, last_calibration, alarm_start;
static unsigned index_next, count, failures, calibrated, buzzing;

typedef struct {
    uint32_t since;
    unsigned pending, active;
} Limit;

static Limit warning, critical;

/* Independent timers keep a brief critical dip from resetting a warning. */
static void update_limit(Limit *limit, uint32_t threshold, uint32_t now)
{
    unsigned change = limit->active ?
        voltage_mv >= threshold + BATTERY_HYSTERESIS_MV :
        voltage_mv < threshold;
    if (!change) {
        limit->pending = 0;
    } else if (!limit->pending) {
        limit->pending = 1;
        limit->since = now;
    } else if (now - limit->since >= BATTERY_CONFIRM_MS) {
        limit->active = !limit->active;
        limit->pending = 0;
    }
}

static void alarm(uint32_t now)
{
    uint32_t elapsed = now - alarm_start;
    unsigned on = (critical.active && elapsed % 500U < 250U) ||
        (!critical.active && warning.active && elapsed % 2000U < 200U);
    if (on != buzzing) {
        Beep_On_Time(on ? BEEP_STATE_ON_ALWAYS : BEEP_STATE_OFF);
        buzzing = on;
    }
}

void Battery_Init(void)
{
    last_calibration = HAL_GetTick();
    calibrated = HAL_ADCEx_Calibration_Start(&hadc1) == HAL_OK;
    state = calibrated ? BATTERY_STARTING : BATTERY_FAULT;
    last_sample = last_calibration;
}

static void sample(uint32_t now)
{
    uint16_t value = 0;
    HAL_StatusTypeDef status = HAL_ADC_Start(&hadc1);
    if (status == HAL_OK) {
        status = HAL_ADC_PollForConversion(&hadc1, 1U);
        if (status == HAL_OK)
            value = (uint16_t)HAL_ADC_GetValue(&hadc1);
    }
    if (HAL_ADC_Stop(&hadc1) != HAL_OK || status != HAL_OK) {
        warning.pending = critical.pending = 0;
        if (++failures >= 3U) {
            /* Retain any existing alarm until good readings confirm recovery. */
            state = BATTERY_FAULT;
            calibrated = 0;
            last_calibration = now;
            count = index_next = sum = 0;
        }
        return;
    }
    failures = 0;
    raw_adc = value;
    if (count == WINDOW)
        sum -= samples[index_next];
    else
        ++count;
    samples[index_next] = value;
    index_next = (index_next + 1U) % WINDOW;
    sum += value;
    if (count < WINDOW)
        return;

    /* VM divider: R24 10k, R29 3.3k, nominal VDDA 3.3V. */
    voltage_mv = (uint16_t)((sum * BATTERY_FULL_SCALE_MV + WINDOW * 4095U / 2U)
                            / (WINDOW * 4095U));
    update_limit(&warning, BATTERY_WARNING_MV, now);
    update_limit(&critical, BATTERY_CRITICAL_MV, now);
    state = critical.active ? BATTERY_CRITICAL :
            warning.active ? BATTERY_WARNING : BATTERY_NORMAL;
}

void Battery_Handle(void)
{
    uint32_t now = HAL_GetTick();
    BatteryState_t previous = state;
    if (!calibrated) {
        if (now - last_calibration >= 1000U)
            Battery_Init();
    } else if (now - last_sample >= SAMPLE_MS) {
        last_sample = now;
        sample(now);
    }
    if (state != previous && (state == BATTERY_WARNING || state == BATTERY_CRITICAL))
        alarm_start = now;
    alarm(now);
}

uint16_t Battery_GetVoltage_mV(void) { return voltage_mv; }
uint16_t Battery_GetRawADC(void) { return raw_adc; }
BatteryState_t Battery_GetState(void) { return state; }

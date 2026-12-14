#include "UI.h"
#include "bsp_ssd1306.h"
#include "bsp_key.h"
#include "navigation.h"

#define KEY1_SCAN_MS        10u
#define KEY1_DEBOUNCE_MS    20u
#define KEY1_LONG_PRESS_MS  1000u

typedef enum
{
    SELECT_START_ZONE,
    SELECT_SAFETY_ZONE,
    WAIT_START,
    SELECTION_LOCKED
} selection_stage_t;

static selection_stage_t selection_stage = SELECT_START_ZONE;
static uint8_t host_phase;
static uint8_t imu_ready = 0xffu;
static uint8_t selected_zone = 1;
static uint8_t selected_safety = 1;


static char zone_label[4][20] = {
    "zgydsb",        
    "wsydsb",        
    "cxndsb",        
    "csrdsb",       
};

static void UI_DrawSelection(void)
{
    char zone[] = "Zone 0";
    char *safety = selected_safety == 1u ? "RED 1" : "BLUE 2";
    zone[5] = (char)('0' + selected_zone);

    SSD1306_Fill(SSD1306_COLOR_BLACK);
    SSD1306_GotoXY(0, 0);
    if (selection_stage >= WAIT_START)
    {
        char *label = "Selected / WAIT";
        if (host_phase == NAV_PHASE_END)
            label = "STOPPED";
        else if (selection_stage == SELECTION_LOCKED)
            label = host_phase == NAV_PHASE_RUNNING ? "RUNNING" : "Start sent";
        else if (host_phase == NAV_PHASE_READY)
            label = "READY  Tap:Start";
        SSD1306_Puts(label, &Font_7x10, SSD1306_COLOR_WHITE);
        SSD1306_GotoXY(0, 11);
        SSD1306_Puts("Start", &Font_7x10, SSD1306_COLOR_WHITE);
        SSD1306_GotoXY(56, 11);
        SSD1306_Puts(zone, &Font_7x10, SSD1306_COLOR_WHITE);
        SSD1306_GotoXY(0, 21);
        SSD1306_Puts("Safety", &Font_7x10, SSD1306_COLOR_WHITE);
        SSD1306_GotoXY(56, 21);
        SSD1306_Puts(safety, &Font_7x10, SSD1306_COLOR_WHITE);
    }
    else
    {
        uint8_t selecting_start = selection_stage == SELECT_START_ZONE;
        SSD1306_Puts(selecting_start ? "1/2 Start" : "2/2 Safety",
                     &Font_7x10, SSD1306_COLOR_WHITE);
        SSD1306_GotoXY(77, 0);
        SSD1306_Puts(imu_ready ? "IMU OK" : "IMU ERR", &Font_7x10, SSD1306_COLOR_WHITE);
        SSD1306_GotoXY(0, 11);
        SSD1306_Puts(selecting_start ? zone : safety, &Font_7x10, SSD1306_COLOR_WHITE);
        SSD1306_GotoXY(70, 11);
        SSD1306_Puts(selecting_start ? zone_label[selected_zone - 1u] : zone,
                     &Font_7x10, SSD1306_COLOR_WHITE);
        SSD1306_GotoXY(0, 21);
        SSD1306_Puts("Tap:Next  Hold:OK", &Font_7x10, SSD1306_COLOR_WHITE);
    }
    SSD1306_UpdateScreen();
}


void UI_Init(void)
{
    SSD1306_Init();
    SSD1306_Fill(SSD1306_COLOR_BLACK);
    SSD1306_GotoXY(0, 0);
    SSD1306_Puts("IMU CAL", &Font_7x10, SSD1306_COLOR_WHITE);
    SSD1306_GotoXY(0, 16);
    SSD1306_Puts("Keep still...", &Font_7x10, SSD1306_COLOR_WHITE);
    SSD1306_UpdateScreen();
}

void UI_Handle(void)
{
    static uint32_t last_sample_ms;
    static uint32_t raw_changed_ms;
    static uint32_t pressed_ms;
    static uint8_t raw_pressed = KEY_RELEASE;
    static uint8_t stable_pressed = KEY_RELEASE;
    static uint8_t long_press_sent;
    static uint8_t start_armed;
    uint32_t now = HAL_GetTick();

    if (now - last_sample_ms < KEY1_SCAN_MS)
        return;
    last_sample_ms = now;

    if (selection_stage < WAIT_START && imu_ready != (Yaw_Flags() & NAV_FLAG_IMU_READY))
    {
        imu_ready = Yaw_Flags() & NAV_FLAG_IMU_READY;
        UI_DrawSelection();
    }
    if (selection_stage >= WAIT_START && host_phase != Nav_Phase())
    {
        host_phase = Nav_Phase();
        UI_DrawSelection();
    }
    if (selection_stage == SELECTION_LOCKED)
        return;
    uint8_t pressed = Key1_IsPressed();
    if (pressed != raw_pressed)
    {
        raw_pressed = pressed;
        raw_changed_ms = now;
    }

    if (raw_pressed != stable_pressed && now - raw_changed_ms >= KEY1_DEBOUNCE_MS)
    {
        stable_pressed = raw_pressed;
        if (stable_pressed == KEY_PRESS)
        {
            pressed_ms = raw_changed_ms;
            long_press_sent = 0u;
            start_armed = selection_stage == WAIT_START && host_phase == NAV_PHASE_READY;
        }
        else if (!long_press_sent)
        {
            if (selection_stage == SELECT_START_ZONE)
                selected_zone = (uint8_t)((selected_zone % 4u) + 1u);
            else if (selection_stage == SELECT_SAFETY_ZONE)
                selected_safety = (uint8_t)(3u - selected_safety);
            else if (start_armed && host_phase == NAV_PHASE_READY &&
                     raw_changed_ms - pressed_ms < KEY1_LONG_PRESS_MS)
            {
                Nav_Start();
                selection_stage = SELECTION_LOCKED;
            }
            UI_DrawSelection();
        }
    }

    if (selection_stage < WAIT_START && stable_pressed == KEY_PRESS && raw_pressed == KEY_PRESS &&
        !long_press_sent && now - pressed_ms >= KEY1_LONG_PRESS_MS)
    {
        long_press_sent = 1u;
        if (selection_stage == SELECT_START_ZONE)
        {
            Nav_ReportSelection(selected_zone, 0u);
            selection_stage = SELECT_SAFETY_ZONE;
        }
        else
        {
            Nav_ReportSelection(selected_zone, selected_safety);
            selection_stage = WAIT_START;
        }
        UI_DrawSelection();
    }
}

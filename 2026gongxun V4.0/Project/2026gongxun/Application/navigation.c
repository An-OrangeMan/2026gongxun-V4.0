#include "navigation.h"
#include "usart.h"
#include "control.h"


/* 接收缓冲：最长帧 10 字节，留点余量 */
static uint8_t  rx_buf[16];
static uint8_t  rx_len = 0;

static volatile nav_cmd_t s_cmd = {0, 0, 0};
static volatile uint32_t s_cmd_ms = 0;
/* USART1 写入，底盘任务取走。速度帧保持 200ms，定角帧只消费一次。 */
static volatile uint8_t s_drive;
static volatile int16_t s_turn;

/* 夹爪：收到一次就保持，不带超时 */
static uint8_t   s_grip_close = 0;
static uint8_t   s_has_grip  = 0;

static uint32_t  s_tx_ms = 0;
static volatile uint16_t s_pending_selection = 0;
static volatile uint16_t s_selection;
static volatile uint8_t s_phase;
static volatile uint32_t s_phase_ms;
static volatile uint8_t s_start_pending;
static volatile uint8_t s_servo;


/* CRC8：多项式 0x31，初值 0x00 */
static uint8_t crc8(const uint8_t *d, uint8_t n)
{
    uint8_t crc = 0x00;

    while (n--)
    {
        crc ^= *d++;
        for (uint8_t i = 0; i < 8; i++)
        {
            crc = (crc & 0x80u) ? (uint8_t)((crc << 1) ^ 0x31u) : (uint8_t)(crc << 1);
        }
    }
    return crc;
}


void Nav_Init(void)
{
    rx_len    = 0;
    s_drive = 0;
    Yaw_Cancel();
    s_cmd.vx  = 0;
    s_cmd.vy  = 0;
    s_cmd.wz  = 0;
    s_tx_ms   = 0;
    s_pending_selection = 0;
    s_selection = 0;
    s_phase = NAV_PHASE_WAIT;
    s_start_pending = 0;
    s_servo = 0;
    s_has_grip = 0;

    /* 启动 USART1 接收中断（逐字节进 Nav_FeedByte） */
    __HAL_UART_CLEAR_OREFLAG(&huart1);
    __HAL_UART_ENABLE_IT(&huart1, UART_IT_RXNE);
}


/* 逐字节解析，放在 USART1 的 RXNE 中断里调用，必须够快。 */
void Nav_FeedByte(uint8_t b)
{
    /* --- 帧头同步 --- */
    if (rx_len == 0u)
    {
        if (b == NAV_SOF0) rx_buf[rx_len++] = b;
        return;
    }
    if (rx_len == 1u)
    {
        if (b == NAV_SOF1)       rx_buf[rx_len++] = b;
        else if (b != NAV_SOF0)  rx_len = 0;
        return;
    }

    if (rx_len >= sizeof(rx_buf)) { rx_len = 0; return; }
    rx_buf[rx_len++] = b;

    /* --- 第 3 个字节是命令字，决定整帧长度 --- */
    if (rx_len < 3u) return;

    uint8_t need;
    switch (rx_buf[2])
    {
    case NAV_CMD_VELOCITY: need = NAV_CMD_LEN;  break;
    case NAV_CMD_STOP:     need = NAV_STOP_LEN; break;
    case NAV_CMD_PHASE:    need = NAV_PHASE_LEN; break;
    case NAV_CMD_TURN:     need = NAV_TURN_LEN; break;
    case NAV_CMD_GRIP:     need = NAV_GRIP_LEN; break;
    default:               rx_len = 0; return;  /* 未知命令，重新找帧头 */
    }

    if (rx_len < need) return;

    /* --- 校验 --- */
    if (crc8(&rx_buf[2], (uint8_t)(need - 3u)) == rx_buf[need - 1u])
    {
        if (rx_buf[2] == NAV_CMD_VELOCITY)
        {
            s_cmd.vx  = (int16_t)((uint16_t)rx_buf[3] | ((uint16_t)rx_buf[4] << 8));
            s_cmd.vy  = (int16_t)((uint16_t)rx_buf[5] | ((uint16_t)rx_buf[6] << 8));
            s_cmd.wz  = (int16_t)((uint16_t)rx_buf[7] | ((uint16_t)rx_buf[8] << 8));
            s_cmd_ms  = HAL_GetTick();
            s_drive = NAV_CMD_VELOCITY;
        }
        else if (rx_buf[2] == NAV_CMD_TURN)
        {
            int16_t angle = (int16_t)((uint16_t)rx_buf[3] | ((uint16_t)rx_buf[4] << 8));
            if ((angle >= 10 && angle <= 3600) || (angle <= -10 && angle >= -3600))
            {
                s_turn = angle;
                s_drive = NAV_CMD_TURN;
            }
        }
        else if (rx_buf[2] == NAV_CMD_PHASE)
        {
            if (rx_buf[3] <= NAV_PHASE_END)
            {
                s_phase = rx_buf[3];
                s_phase_ms = HAL_GetTick();
                if (s_phase == NAV_PHASE_END)
                    s_drive = NAV_CMD_STOP;
                if (s_phase != NAV_PHASE_READY)
                    s_start_pending = 0;
            }
        }
        else if (rx_buf[2] == NAV_CMD_GRIP)
        {
            if (!s_has_grip || s_grip_close != rx_buf[3])
                s_servo = 0;
            s_grip_close = (uint8_t)(rx_buf[3] != 0u);
            s_has_grip   = 1;
        }
        else /* NAV_CMD_STOP */
        {
            s_drive = NAV_CMD_STOP;
        }
    }

    rx_len = 0;
}


uint8_t Nav_GetCmd(nav_cmd_t *out)
{
    /* 只在读取中断投递的整条命令时关中断，浮点控制在临界区外。 */
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    uint8_t drive = s_drive;
    int16_t request = 0;
    if (drive == NAV_CMD_VELOCITY)
    {
        if (HAL_GetTick() - s_cmd_ms > NAV_CMD_TIMEOUT_MS)
            drive = s_drive = NAV_CMD_STOP;
        else if (out)
            *out = s_cmd;
    }
    else
    {
        if (drive == NAV_CMD_TURN)
            request = s_turn;
        s_drive = 0;
    }
    __set_PRIMASK(mask);

    if (drive == NAV_CMD_STOP || drive == NAV_CMD_VELOCITY)
    {
        Yaw_Cancel();
        return drive == NAV_CMD_VELOCITY;
    }

    int16_t wz;
    if (!Yaw_TurnStep(request, &wz))
        return 0;
    if (out)
    {
        out->vx = out->vy = 0;
        out->wz = wz;
    }
    return 1;
}


uint8_t Nav_GetGrip(uint8_t *close)
{
    if (!s_has_grip)
        return 0;

    if (close != 0)
        *close = s_grip_close;

    return 1;
}


void Nav_ReportSelection(uint8_t start_zone, uint8_t safety_zone)
{
    uint16_t choice = (uint16_t)(((uint16_t)start_zone << 8) | safety_zone);
    if (safety_zone)
        s_selection = choice;
    s_pending_selection = choice;
}

uint8_t Nav_Phase(void)
{
    return HAL_GetTick() - s_phase_ms < NAV_PHASE_TIMEOUT_MS ? s_phase : NAV_PHASE_WAIT;
}

void Nav_Start(void)
{
    if (s_selection && Nav_Phase() == NAV_PHASE_READY)
        s_start_pending = 1;
}

void Nav_SetServoFeedback(uint8_t feedback)
{
    s_servo = feedback;
}


void Nav_SendStatus(uint8_t flags)
{
    static uint32_t last_diag_ms;
    uint8_t  buf[NAV_STATUS_LEN + NAV_START_SELECTION_LEN];
    uint8_t  n = 0;
    uint32_t now = HAL_GetTick();

    /* 限速：默认 30ms 一次（约 33Hz） */
    if (s_tx_ms != 0u && (now - s_tx_ms) < NAV_TX_PERIOD_MS)
        return;
    s_tx_ms = now;

    buf[n++] = NAV_SOF0;
    buf[n++] = NAV_SOF1;
    buf[n++] = NAV_TX_STATUS;
    flags |= Yaw_Flags();
    buf[n++] = flags;
    uint8_t feedback = s_servo;
    uint8_t stopped = 1;
    for (uint8_t i = 0; i < MOTOR_NUM; ++i)
        if (motor_speed_set[i] || motor[i].cur_speed < -1 || motor[i].cur_speed > 1)
            stopped = 0;
    if (stopped)
        feedback |= NAV_FB_STOPPED;
    /* 重放已确认的组合用于迟到的上位机恢复定位，不重放启动事件。 */
    uint16_t choice = s_selection;
    if (choice)
        feedback |= NAV_FB_SELECTED | ((choice >> 8) << 3) | (((uint8_t)choice - 1u) << 6);
    buf[n++] = feedback;

    buf[n] = crc8(&buf[2], (uint8_t)(n - 2u));
    n++;

    /* 复用底盘任务的串口发送，避免两个任务同时写 USART1。 */
    uint16_t selection = s_pending_selection;
    if (Nav_Phase() != NAV_PHASE_READY)
        s_start_pending = 0;
    uint8_t start = s_start_pending;
    if (start)
        selection = choice;
    if (selection != 0u)
    {
        uint8_t safety_zone = (uint8_t)selection;
        buf[n++] = NAV_SOF0;
        buf[n++] = NAV_SOF1;
        uint8_t body = n;
        buf[n++] = start ? NAV_TX_START :
                   (safety_zone != 0u ? NAV_TX_START_SELECTION : NAV_TX_START_ZONE);
        buf[n++] = (uint8_t)(selection >> 8);
        if (safety_zone != 0u)
            buf[n++] = safety_zone;
        buf[n] = crc8(&buf[body], (uint8_t)(n - body));
        n++;
    }

    else if (!(flags & NAV_FLAG_IMU_READY) && now - last_diag_ms >= 500u)
    {
        /* Use the free six-byte event slot. Selection and start always win. */
        last_diag_ms = now;
        buf[n++] = NAV_SOF0;
        buf[n++] = NAV_SOF1;
        buf[n++] = NAV_TX_IMU_DIAG;
        Yaw_Diagnostic(&buf[n], &buf[n + 1u]);
        n += 2u;
        buf[n] = crc8(&buf[n - 3u], 3u);
        n++;
    }

    if (HAL_UART_Transmit(&huart1, buf, n, 10) == HAL_OK && selection != 0u)
        s_pending_selection = 0u;
}

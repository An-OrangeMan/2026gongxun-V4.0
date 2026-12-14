#include "remote_control.h"
#include "usart.h"
#include <string.h>

/* ------------------------------------------------------------------
 * 接收方案
 *
 * USART2 配 100k / 8E1，板上 SBUS 口经 SS8050 反相后接到 PA3(RXD2)。
 * 这里直接用裸 DMA + 循环模式，绕开 HAL 的 UART 状态机：
 *   1) DMA1_CH6 循环搬 DR -> rc_rx_buf，永不停止、不开中断
 *   2) 任务里以 1 kHz 轮询 UART 空闲标志
 *   3) 每次空闲时算「本次新增了多少字节」，正好一帧就解析
 *
 * 为什么要这样：原代码用 32 字节缓冲 + NORMAL DMA，但一帧只有 18 字节，
 * DMA 会先凑满 32 才完成，算出来 len=32，`len == 18` 永远不成立，
 * 于是几乎所有帧都被丢掉，遥控数据根本不更新。
 *
 * 循环 DMA 的另一个好处：帧长恒定，每次空闲新增的字节数就恒定，
 * 不需要找回帧头。上电时哪怕从半帧开始，也只是第一帧丢弃，之后自动正确。
 * ------------------------------------------------------------------ */

static uint8_t   rc_rx_buf[RC_DMA_BUF_LEN];
RC_ctrl_t rc_ctrl;
static uint16_t  rc_last_pos = 0;              /* 上次处理时的 DMA 写指针 */
static volatile uint32_t rc_last_ms = 0;
static volatile uint8_t  rc_got_frame = 0;


/* 解析 18 字节 DBUS 数据，成功返回 1 */
static uint8_t rc_parse(const uint8_t *b, RC_ctrl_t *rc)
{
    uint16_t c[4];
    uint8_t  s1, s2;

    c[0] = (uint16_t)((b[0] | ((uint16_t)b[1] << 8)) & 0x07FF);
    c[1] = (uint16_t)(((b[1] >> 3) | ((uint16_t)b[2] << 5)) & 0x07FF);
    c[2] = (uint16_t)(((b[2] >> 6) | ((uint16_t)b[3] << 2) | ((uint16_t)b[4] << 10)) & 0x07FF);
    c[3] = (uint16_t)(((b[4] >> 1) | ((uint16_t)b[5] << 7)) & 0x07FF);
    s1   = (uint8_t)((b[5] >> 4) & 0x03);
    s2   = (uint8_t)((b[5] >> 6) & 0x03);

    /* 有效性检查：开关只能是 1/2/3，四个主通道必须落在 364~1684。
     * 帧错位、波特率不对、遥控器没开时这里基本都会拦下来。 */
    if (s1 == 0u || s1 > 3u) return 0;
    if (s2 == 0u || s2 > 3u) return 0;
    for (int i = 0; i < 4; i++)
    {
        if (c[i] < RC_CH_VALUE_MIN || c[i] > RC_CH_VALUE_MAX) return 0;
    }

    for (int i = 0; i < 4; i++)
    {
        int32_t v = (int32_t)c[i] - (int32_t)RC_CH_VALUE_MID;
        if (v > -RC_STICK_DEADBAND && v < RC_STICK_DEADBAND) v = 0;
        rc->rc.ch[i] = (int16_t)v;
    }
    rc->rc.s[0] = s1;
    rc->rc.s[1] = s2;
    return 1;
}


void remote_control_init(void)
{
    memset(&rc_ctrl, 0, sizeof(rc_ctrl));
    rc_ctrl.rc.s[0] = RC_SW_DOWN;
    rc_ctrl.rc.s[1] = RC_SW_DOWN;

    rc_last_pos  = 0;
    rc_got_frame = 0;

    /* 裸 DMA：循环搬运，不开中断，永不停止。
     * 用 huart2.hdmarx 而不是 hdma_usart2_rx —— 后者没在 usart.h 里导出。 */
    HAL_DMA_Start(huart2.hdmarx,
                  (uint32_t)&huart2.Instance->DR,
                  (uint32_t)rc_rx_buf,
                  RC_DMA_BUF_LEN);

    /* 打开 USART2 的 DMA 接收请求 */
    SET_BIT(huart2.Instance->CR3, USART_CR3_DMAR);

    __HAL_UART_CLEAR_IDLEFLAG(&huart2);
}


void remote_control_update(void)
{
    uint32_t remain, pos, n, flen, i;
    uint8_t  f[RC_DBUS_FRAME_LEN + 1u];
    const uint8_t *pf;

    if (__HAL_UART_GET_FLAG(&huart2, UART_FLAG_IDLE) == RESET)
    {
        return;
    }
    /* 清空闲标志需要读 SR 再读 DR，此时线上是空闲的，不会吃掉有效字节 */
    __HAL_UART_CLEAR_IDLEFLAG(&huart2);

    remain = __HAL_DMA_GET_COUNTER(huart2.hdmarx);
    pos    = RC_DMA_BUF_LEN - remain;
    if (pos >= RC_DMA_BUF_LEN) pos = 0;          /* 刚好走满一圈 */

    /* 本次空闲新增了多少字节（环形差分） */
    n = (pos + RC_DMA_BUF_LEN - rc_last_pos) % RC_DMA_BUF_LEN;
    rc_last_pos = pos;

    /* 标准 DBUS 是 18 字节；个别接收机会在前面多一个 0x20 帧头，那就是 19 字节 */
    if (n == RC_DBUS_FRAME_LEN)
    {
        flen = RC_DBUS_FRAME_LEN;
    }
    else if (n == RC_DBUS_FRAME_LEN + 1u)
    {
        flen = RC_DBUS_FRAME_LEN + 1u;
    }
    else
    {
        /* 上电第一帧可能是半帧，或者波特率/接线不对，丢掉等下一帧 */
        return;
    }

    /* 取 buffer 里以 pos 结尾、长度 flen 的那一段 */
    for (i = 0; i < flen; i++)
    {
        f[i] = rc_rx_buf[(pos + RC_DMA_BUF_LEN - flen + i) % RC_DMA_BUF_LEN];
    }

    /* 19 字节且首字节是 0x20，就跳过帧头再解析 */
    pf = ((flen == RC_DBUS_FRAME_LEN + 1u) && (f[0] == 0x20u)) ? &f[1] : &f[0];

    if (rc_parse(pf, &rc_ctrl))
    {
        rc_last_ms   = HAL_GetTick();
        rc_got_frame = 1;
    }
}


const RC_ctrl_t *get_remote_control_point(void)
{
    return &rc_ctrl;
}


uint8_t RC_is_lost(void)
{
    if (!rc_got_frame)
    {
        return 1;
    }
    return (HAL_GetTick() - rc_last_ms) > RC_LOST_TIMEOUT_MS;
}

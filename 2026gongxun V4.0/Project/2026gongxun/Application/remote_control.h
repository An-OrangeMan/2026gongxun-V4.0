#ifndef REMOTE_CONTROL_H
#define REMOTE_CONTROL_H

#include "struct_typedef.h"

/* ==================== DJI DR16 / DBUS ====================
 * 一帧 18 字节，100 kbps，8 数据位 + 偶校验 + 1 停止位。
 *
 *   字节 0..5   : ch0..ch3 各 11 bit（byte5 高 4 位放 s1/s2）
 *   字节 6..13  : 鼠标 x/y/z + 左右键
 *   字节 14..15 : 键盘
 *   字节 16..17 : ch4
 *
 * 注意：DBUS 帧 **没有帧头字节，也没有校验和**。
 * 同步完全靠「串口空闲 + 18 字节对齐」——这就是原代码里那个
 * `sbus_buf[0] == 0x20` 判断必须删掉的原因：byte0 是 ch0 的低 8 位，
 * 不是帧头，那个判断会把绝大多数正常帧直接扔掉。
 * ======================================================= */

/* 暂停 DR16 遥控输入。恢复前先核对 USART2 的字长和 DMA 循环模式。 */
/* #define USE_DR16_REMOTE */

#define RC_DBUS_FRAME_LEN   18u
#define RC_DMA_BUF_LEN      36u          /* 2 帧，循环 DMA 用 */

#define RC_CH_VALUE_MIN     364
#define RC_CH_VALUE_MID     1024
#define RC_CH_VALUE_MAX     1684
#define RC_CH_RANGE         660          /* 摇杆单边行程，用于归一化 */

/* 三档开关取值 */
#define RC_SW_UP            1
#define RC_SW_MID           3
#define RC_SW_DOWN          2

#define RC_STICK_DEADBAND   15           /* 摇杆中位死区（±660 尺度） */

#define RC_LOST_TIMEOUT_MS  100u         /* 超过 100ms 没收到有效帧 = 失联 */

/* 通道含义（DR16 布局）
 *   ch[0] 右摇杆 左右
 *   ch[1] 右摇杆 上下
 *   ch[2] 左摇杆 左右
 *   ch[3] 左摇杆 上下
 * 数值已减去中位 1024，范围约 ±660。 */
typedef struct
{
    struct
    {
        int16_t ch[4];
        uint8_t s[2];        /* s[0] 左开关, s[1] 右开关 */
    } rc;
} RC_ctrl_t;

void remote_control_init(void);
/* 1 kHz 轮询：读串口空闲标志，够一帧就解析 */
void remote_control_update(void);
const RC_ctrl_t *get_remote_control_point(void);
/* 1 = 没收到有效帧（或超时），上层必须停车 */
uint8_t RC_is_lost(void);

#endif

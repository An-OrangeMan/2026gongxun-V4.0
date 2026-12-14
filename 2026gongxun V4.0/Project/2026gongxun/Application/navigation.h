#ifndef __NAVIGATION_H
#define __NAVIGATION_H

#include "main.h"
#include "yaw_turn.h"

/* ==========================================================
 *  上位机导航控制接口（USART1, 115200 8N1, 接 micro USB 那一路）
 *
 *  分工：导航算法（定位、路径规划、到点判断）全部在上位机跑，
 *        下位机执行速度、相对定角和机构指令，并上报状态。
 *
 *  ---------- 下行：上位机 → STM32 ----------
 *  速度指令 NAV_CMD_VELOCITY（10 字节）
 *    [0]0xAA [1]0x55 [2]0x01
 *    [3]vx_L [4]vx_H   int16  mm/s   前进为正
 *    [5]vy_L [6]vy_H   int16  mm/s   左移为正
 *    [7]wz_L [8]wz_H   int16  mrad/s 逆时针为正
 *    [9]CRC8
 *
 *  急停 NAV_CMD_STOP（4 字节）
 *    [0]0xAA [1]0x55 [2]0x02 [3]CRC8
 *
 *  夹爪 NAV_CMD_GRIP（5 字节）
 *    [0]0xAA [1]0x55 [2]0x03 [3]open_close [4]CRC8
 *      open_close: 0x00 = 张开, 0x01 = 闭合
 *    下位机自己处理镜像舵机的补角，上位机不用管。
 *
 *  相对定角 NAV_CMD_TURN（6 字节，单次发送）
 *    AA 55 05 angle_L angle_H CRC8，int16 小端 0.1°，逆时针为正。
 *    从当前车头起算，范围 ±1.0° 到 ±360.0°。速度帧和停止帧取消定角。
 *    0x81 的 flags 高位见 yaw_turn.h。
 *
 *  ---------- 上行：STM32 → 上位机 ----------
 *  状态帧 NAV_TX_STATUS（6 字节）@ 约 33Hz
 *    [0]0xAA [1]0x55 [2]0x81 [3]flags [4]反馈（见 NAV_FB_*） [5]CRC8
 *  flags：见下面 NAV_FLAG_* 定义。
 *
 *  出发区确认 NAV_TX_START_ZONE（5 字节，第一次长按 KEY1）
 *    [0]0xAA [1]0x55 [2]0x82 [3]start_zone [4]CRC8
 *  完整选择 NAV_TX_START_SELECTION（6 字节，第二次长按 KEY1）
 *    [0]0xAA [1]0x55 [2]0x83 [3]start_zone [4]safety_zone [5]CRC8
 *    start_zone: 1–4；safety_zone: 1=红，2=蓝。
 *
 *  主机阶段 0x04 [0等待/1就绪/2运行/3结束]，比赛模式周期下发。
 *  就绪后短按 KEY1，上行 0x84 [start_zone, safety_zone]。仅此帧允许起跑。
 *  下位机不上报位姿 —— 定位由上位机用雷达做绝对定位。
 *
 *  CRC8：多项式 0x31，初值 0x00，覆盖 [2] 到 CRC 前一字节
 * ========================================================== */

#define NAV_SOF0                0xAA
#define NAV_SOF1                0x55

#define NAV_CMD_VELOCITY        0x01
#define NAV_CMD_STOP            0x02
#define NAV_CMD_GRIP            0x03
#define NAV_CMD_PHASE           0x04
#define NAV_CMD_TURN            0x05
#define NAV_TURN_LEN            6u
#define NAV_TX_START            0x84
#define NAV_TX_IMU_DIAG         0x85  /* AA 55 85 ImuResult I2C_address CRC8 */
#define NAV_TX_STATUS           0x81
#define NAV_TX_START_ZONE       0x82
#define NAV_TX_START_SELECTION  0x83

#define NAV_PHASE_WAIT          0u
#define NAV_PHASE_READY         1u
#define NAV_PHASE_RUNNING       2u
#define NAV_PHASE_END           3u
#define NAV_PHASE_TIMEOUT_MS    500u

/* 0x81 第 4 个索引字节。舵机反馈为 PWM 角度已写完，无物理位置传感器。 */
#define NAV_FB_STOPPED          0x01u
#define NAV_FB_OPEN             0x02u
#define NAV_FB_CLOSED           0x04u
#define NAV_FB_SELECTED         0x80u  /* bit 3..5 出发区，bit 6 蓝方 */

#define NAV_CMD_LEN             10u
#define NAV_STOP_LEN            4u
#define NAV_PHASE_LEN           5u
#define NAV_GRIP_LEN            5u
#define NAV_STATUS_LEN          6u
#define NAV_START_SELECTION_LEN 6u

/* 超过这个时间，底盘停止执行上一次导航速度。 */
#define NAV_CMD_TIMEOUT_MS      200u

/* 上行上报周期 */
#define NAV_TX_PERIOD_MS        30u

/* flags 位定义 */
#define NAV_FLAG_RC             0x01u    /* 遥控正在接管 */
#define NAV_FLAG_TIMEOUT        0x02u    /* 上位机指令超时 */
#define NAV_FLAG_ENC_ERR        0x04u    /* 编码器异常 */


typedef struct
{
    int16_t vx;      /* mm/s   前进为正 */
    int16_t vy;      /* mm/s   左移为正 */
    int16_t wz;      /* mrad/s 逆时针为正 */
} nav_cmd_t;


void    Nav_Init(void);
void    Nav_FeedByte(uint8_t b);             /* 在 USART1 中断里调用 */

/* 底盘任务调用。返回 1 表示有新鲜速度帧或正在执行本地定角 */
uint8_t Nav_GetCmd(nav_cmd_t *out);

/* 取夹爪指令：返回 1 表示收到过夹爪命令。
 * *close: 1 = 闭合, 0 = 张开。
 * 注意夹爪不带超时 —— 收到一次就保持，避免上位机偶尔丢帧导致夹爪乱开。 */
uint8_t Nav_GetGrip(uint8_t *close);

/* 安全区为 0 时发送出发区确认，否则发送完整选择。由底盘任务随心跳发送。 */
void    Nav_ReportSelection(uint8_t start_zone, uint8_t safety_zone);

uint8_t Nav_Phase(void);
void    Nav_Start(void);
void    Nav_SetServoFeedback(uint8_t feedback);

/* 上报状态帧（内部按 NAV_TX_PERIOD_MS 限速）。 */
void    Nav_SendStatus(uint8_t flags);

#endif

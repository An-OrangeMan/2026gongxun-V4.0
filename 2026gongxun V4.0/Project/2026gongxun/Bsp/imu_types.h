#ifndef IMU_TYPES_H
#define IMU_TYPES_H
#include <stdint.h>
typedef enum {
    IMU_OK = 0, IMU_NO_DATA, IMU_IO_ERROR, IMU_NOT_FOUND,
    IMU_CONFIG_ERROR, IMU_TIMEOUT, IMU_OVERFLOW,
    IMU_BUS_STUCK = 7, IMU_UNSTABLE = 8, IMU_STALE = 9
} ImuResult;
/* Chip counts are never axis-transformed. Physical vectors use body (+X,-Y,-Z)
 * to match the supplied ROS board firmware. Change all three sensors together
 * when porting to a board with a different physical mounting. */
static inline int16_t IMU_LE16(const uint8_t *p)
{
    return (int16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}
#endif

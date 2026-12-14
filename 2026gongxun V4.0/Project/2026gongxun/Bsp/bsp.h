#ifndef __BSP_H__
#define __BSP_H__

/* Import HAL related library  导入HAL相关库 */
#include "main.h"
#include "gpio.h"
#include "tim.h"
#include "usart.h"

#include "stm32f1xx_hal.h"
#include "stm32f103xe.h"


/* Import device driver library  导入设备驱动库 */
#include "bsp_beep.h"
#include "bsp_key.h"
#include "bsp_motor.h"
#include "bsp_encoder.h"
#include "bsp_uart.h"
#include "bsp_motion.h"
#include "pid.h"


#include "stdio.h"


/* DEFINE */
#define LED_ON()         HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, SET)
#define LED_OFF()        HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, RESET)
#define LED_TOGGLE()     HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_13)


/* functions */
void Bsp_Init(void);
void Bsp_Loop(void);


#endif /* __BSP_H__ */

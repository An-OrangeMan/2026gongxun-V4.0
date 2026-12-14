#ifndef BSP_IO_I2C_H_
#define BSP_IO_I2C_H_

#include "bsp.h"

//#define SCL_GPIO_Port   GPIOB
//#define SCL_Pin         GPIO_PIN_10
//#define SDA_GPIO_Port   GPIOB
//#define SDA_Pin         GPIO_PIN_11

// SCL PB10, SDA PB11
#define SDA_IN()                     \
    {                                    \
        GPIOB->CRH &= 0XFFFF0FFF;        \
        GPIOB->CRH |= (uint32_t)8 << 12; \
    }
#define SDA_OUT()                    \
    {                                    \
        GPIOB->CRH &= 0XFFFF0FFF;        \
        GPIOB->CRH |= (uint32_t)3 << 12; \
    }


#define IIC_SCL(a) HAL_GPIO_WritePin(GPIOB, GPIO_PIN_10, a)
#define IIC_SDA(a) HAL_GPIO_WritePin(GPIOB, GPIO_PIN_11, a)
#define READ_SDA HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_11)


void IIC_Delay(void);
void IIC_Init(void);
void IIC_Start(void);
void IIC_Stop(void);
void IIC_Send_Byte(uint8_t txd);
uint8_t IIC_Read_Byte(unsigned char ack);
uint8_t IIC_Wait_Ack(void);
void IIC_Ack(void);
void IIC_NAck(void);



uint8_t IIC_Write_Byte(uint8_t addr, uint8_t reg, uint8_t data);
uint8_t IIC_Write_Len(uint8_t addr, uint8_t reg, uint8_t len, uint8_t *buf);

#endif /* BSP_IO_I2C_H_ */

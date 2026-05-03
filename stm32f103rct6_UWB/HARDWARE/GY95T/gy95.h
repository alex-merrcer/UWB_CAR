#ifndef _GY95_H
#define _GY95_H

#include "sys.h"

/* GY95T software I2C pins — moved from PB8/PB9 to PB12/PB13
 * to avoid conflict with CAN (PB8=CAN_RX, PB9=CAN_TX) */
#define SCL_H() GPIOB->BSRR = GPIO_Pin_12
#define SCL_L() GPIOB->BRR = GPIO_Pin_12

#define SDA_H() GPIOB->BSRR = GPIO_Pin_13
#define SDA_L() GPIOB->BRR = GPIO_Pin_13

#define SCL_read() GPIO_ReadInputDataBit(GPIOB, GPIO_Pin_12)
#define SDA_read() GPIO_ReadInputDataBit(GPIOB, GPIO_Pin_13)

#define GY95_SCL_GPIO_PIN GPIO_Pin_12
#define GY95_SDA_GPIO_PIN GPIO_Pin_13

#define GY95_Int_GPIO_PIN GPIO_Pin_5

#define GY95_GPIO_PORT GPIOB


void GY95_input_Int(void);
void Gy_Init(void);
void I2C_GY95_GPIO_Config(void);
float GY95_start(void);
float GY95_now(void);
float GY95_now_180(void);

u8 Single_WriteI2C_byte(u8 Slave_Address, u8 REG_Address, u8 data);

u8 Single_ReadI2C(u8 Slave_Address, u8 REG_Address, u8 *REG_data, u8 length);

#endif

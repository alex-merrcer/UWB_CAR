#ifndef __GY95_H
#define __GY95_H

#include "sys.h"

#define GY95_GPIO_PORT          GPIOB
#define GY95_SCL_GPIO_PIN       GPIO_Pin_12
#define GY95_SDA_GPIO_PIN       GPIO_Pin_13
#define GY95_INT_GPIO_PIN       GPIO_Pin_5

#define SCL_H()                 (GY95_GPIO_PORT->BSRR = GY95_SCL_GPIO_PIN)
#define SCL_L()                 (GY95_GPIO_PORT->BRR = GY95_SCL_GPIO_PIN)
#define SDA_H()                 (GY95_GPIO_PORT->BSRR = GY95_SDA_GPIO_PIN)
#define SDA_L()                 (GY95_GPIO_PORT->BRR = GY95_SDA_GPIO_PIN)
#define SCL_READ()              GPIO_ReadInputDataBit(GY95_GPIO_PORT, GY95_SCL_GPIO_PIN)
#define SDA_READ()              GPIO_ReadInputDataBit(GY95_GPIO_PORT, GY95_SDA_GPIO_PIN)

typedef struct
{
    float raw_yaw_deg;
    float relative_yaw_deg;
    uint8_t ready;
    uint8_t fault;
    uint32_t update_time_ms;
} Gy95Data_t;

void GY95_input_Int(void);
void I2C_GY95_GPIO_Config(void);
void Gy_Init(void);
void gy95_zero_reference(void);
float GY95_start(void);
float GY95_now(void);
float GY95_now_180(void);
void gy95_poll(uint32_t now_ms);
uint8_t gy95_get_data(Gy95Data_t *data);
u8 Single_WriteI2C_byte(u8 slave_address, u8 reg_address, u8 data);
u8 Single_ReadI2C(u8 slave_address, u8 reg_address, u8 *reg_data, u8 length);

#endif

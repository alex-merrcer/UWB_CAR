#ifndef __I2C_H
#define __I2C_H

#include "stm32f4xx.h"

void I2C1_Init(void);
uint8_t I2C1_IsDeviceReady(uint8_t addr, uint32_t timeout);
uint8_t I2C1_Mem_Write(uint8_t devAddr, uint8_t regAddr, uint8_t *data, uint16_t len);
uint8_t I2C1_Mem_Read(uint8_t devAddr, uint8_t regAddr, uint8_t *data, uint16_t len);

#endif

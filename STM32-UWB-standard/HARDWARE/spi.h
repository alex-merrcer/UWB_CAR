#ifndef __SPI_H
#define __SPI_H

#include "stm32f4xx.h"

void SPI1_Init(void);
void SPI1_SetSlowRate(void);
void SPI1_SetFastRate(void);
uint8_t SPI1_ReadWriteByte(uint8_t txdata);

#endif

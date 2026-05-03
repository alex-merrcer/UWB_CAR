#ifndef  __E2PROM_H_
#define  __E2PROM_H_

#include "stm32f4xx.h"

uint8_t e2prom_Init(void);
uint8_t e2prom_Write_Bytes(uint8_t page, uint16_t addr, uint8_t *data, uint16_t length);
uint8_t e2prom_Read_Bytes(uint8_t page, uint16_t addr, uint8_t *data, uint16_t length);
int E2prom_Write(uint8_t addr, uint8_t *data_write, int len);
int E2prom_Read(uint8_t addr, uint8_t *data_read, int len);

#endif

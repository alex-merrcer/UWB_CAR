#ifndef __USART2_H
#define __USART2_H

#include "stm32f4xx.h"

void USART2_Init(uint32_t baudrate);
void USART2_SendData(uint8_t *data, uint16_t len);
int  USART2_GetRxCount(void);
uint8_t USART2_ReadByte(void);

#endif

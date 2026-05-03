#ifndef __CAN_H
#define __CAN_H

#include "stm32f4xx.h"

void CAN1_Init(void);
uint8_t CAN1_SendData(uint32_t id, uint8_t *data, uint8_t len);
void CAN1_RxCallback(CanRxMsg *msg);

#endif

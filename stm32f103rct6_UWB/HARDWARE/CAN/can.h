#ifndef __CAN_H
#define __CAN_H

#include "board.h"

typedef struct {
	__IO CanRxMsg CAN_RxMsg;
	__IO CanTxMsg CAN_TxMsg;
	__IO uint8_t rxFrameFlag;
} CAN_t;

extern __IO CAN_t can;

#endif

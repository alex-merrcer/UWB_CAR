#ifndef __CAN_H
#define __CAN_H

#include "board.h"

typedef struct
{
    __IO CanRxMsg rx_msg;
    __IO CanTxMsg tx_msg;
    __IO uint8_t rx_frame_flag;
} CAN_t;

extern __IO CAN_t can;

uint8_t can_send_std(uint16_t std_id, const uint8_t *data, uint8_t len);

#endif

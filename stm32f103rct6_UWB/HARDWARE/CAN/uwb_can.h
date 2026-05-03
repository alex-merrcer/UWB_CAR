#ifndef __UWB_CAN_H
#define __UWB_CAN_H

#include "sys.h"

typedef struct {
    int16_t dist[4];      /* 4 anchor distances (mm), -1 = invalid */
    float x, y, z;        /* Position coordinates (m) */
    uint8_t valid;        /* Position valid flag */
    uint8_t tag_addr;     /* Tag address */
    uint8_t updated;      /* Data updated flag */
} UwbCanData_t;

void uwb_can_init(void);
void uwb_can_process(void);
void uwb_can_rx_frame(uint32_t ext_id, uint8_t *data, uint8_t dlc);
uint8_t uwb_can_is_updated(void);
UwbCanData_t* uwb_can_get_data(void);

#endif

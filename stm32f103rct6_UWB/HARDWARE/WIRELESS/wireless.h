#ifndef __WIRELESS_H
#define __WIRELESS_H

#include "sys.h"

typedef struct {
    float target_x;       /* Target X coordinate (m) */
    float target_y;       /* Target Y coordinate (m) */
    uint8_t cmd_type;     /* Command type */
    uint8_t valid;        /* Data valid flag */
} WirelessCmd_t;

void wireless_init(void);
void wireless_rx_byte(uint8_t data);
void wireless_process(void);
WirelessCmd_t* wireless_get_cmd(void);

#endif

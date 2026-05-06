#ifndef __WIRELESS_H
#define __WIRELESS_H

#include "nav_types.h"

void wireless_init(void);
void wireless_rx_byte(uint8_t data);
void wireless_process(uint32_t now_ms);
uint8_t wireless_fetch_command(NavCommand *command);

#endif

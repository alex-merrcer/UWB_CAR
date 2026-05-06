#ifndef __USART2_H
#define __USART2_H

#include "sys.h"

void usart2_init(u32 bound);
void usart3_init(u32 bound);
void uart4_init(u32 bound);
void uart5_init(u32 bound);
void usart2_write_byte(uint8_t data);
void usart2_write_bytes(const uint8_t *data, uint16_t len);
void usart2_write_string(const char *text);

#endif

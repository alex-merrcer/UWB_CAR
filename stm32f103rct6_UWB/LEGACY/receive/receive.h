#ifndef __RECEIVE_H 
#define __RECEIVE_H 

#include "sys.h"
#include "usart2.h"
typedef struct
{
  	uint8_t header[2];
	float data[8];
	uint8_t w;
} pack_t;



extern pack_t receive_data;
extern uint8_t receive_state;
 

void Receive_Sation_Data(uint8_t data);
void send_data_(shuju*shuju_1,u8 len);

#endif


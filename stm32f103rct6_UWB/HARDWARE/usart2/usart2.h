#ifndef __USART2_H
#define __USART2_H
#include "stdio.h"	
#include "sys.h" 



//1,增加了对UCOSII的支持
#define USART_REC_LEN1  			200  	//定义最大接收字节数 200
#define EN_USART2_RX 			1		//使能（1）/禁止（0）串口1接收
	  	
typedef struct shuju
{
  u8 sj0;   //帧头
  u8 sj1;		//帧头
  u8 sj2;		//基站0数据
	u8 sj3;		//基站1数据
	u8 sj4;    //基站2数据
  u8 sj5;    //基站3数据
	u8 sj6;			//帧尾
	u8 sj7;
	u8 sj8;    //基站3数据
	u8 sj9;			//帧尾
	u8 sj10;
}shuju;		
			
//typedef struct shuju
//{
//  u8 sj0;   //帧头
//  u8 sj1;		//帧头
//  float sj2;		//基站0数据
//	float sj3;		//基站1数据
//	u8 sj4;    //基站2数据
//  float sj5;    //基站3数据
//	float sj6;			//帧尾
//	float sj7;
//	float sj8;    //基站3数据
//	float sj9;			//帧尾
//	u8 sj10;
//}shuju;		


extern u8  USART_RX_BUF1[USART_REC_LEN1]; //接收缓冲,最大USART_REC_LEN个字节.末字节为换行符 
extern u16 USART_RX_STA1;         		//接收状态标记	


//如果想串口中断接收，请不要注释以下宏定义
void usart2_init(u32 bound);
void usart3_init(u32 bound);
void uart5_init(u32 bound);
void uart4_init(u32 bound);

#endif



#include "sys.h"

#include "usart2.h"

#include "delay.h"

#include "receive.h"

#include "wireless.h"



shuju shuju_1;



void usart2_init(u32 bound){

  //GPIO端口设置

  GPIO_InitTypeDef GPIO_InitStructure;

	USART_InitTypeDef USART_InitStructure;

	NVIC_InitTypeDef NVIC_InitStructure;

	 

	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);	//使能USART1，GPIOA时钟

	RCC_APB1PeriphClockCmd(RCC_APB1Periph_USART2, ENABLE);

  

	//USART1_TX   GPIOA.9

  GPIO_InitStructure.GPIO_Pin = GPIO_Pin_2; //PA.9

  GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;

  GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF_PP;	//复用推挽输出

  GPIO_Init(GPIOA, &GPIO_InitStructure);//初始化GPIOA.9

   

  //USART1_RX	  GPIOA.10初始化

  GPIO_InitStructure.GPIO_Pin = GPIO_Pin_3;//PA10

  GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IN_FLOATING;//浮空输入

  GPIO_Init(GPIOA, &GPIO_InitStructure);//初始化GPIOA.10  



  //Usart1 NVIC 配置

  NVIC_InitStructure.NVIC_IRQChannel = USART2_IRQn;

	NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority=2 ;//抢占优先级3

	NVIC_InitStructure.NVIC_IRQChannelSubPriority = 2;		//子优先级3

	NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;			//IRQ通道使能

	NVIC_Init(&NVIC_InitStructure);	//根据指定的参数初始化VIC寄存器

  

   //USART 初始化设置



	USART_InitStructure.USART_BaudRate = bound;//串口波特率

	USART_InitStructure.USART_WordLength = USART_WordLength_8b;//字长为8位数据格式

	USART_InitStructure.USART_StopBits = USART_StopBits_1;//一个停止位

	USART_InitStructure.USART_Parity = USART_Parity_No;//无奇偶校验位

	USART_InitStructure.USART_HardwareFlowControl = USART_HardwareFlowControl_None;//无硬件数据流控制

	USART_InitStructure.USART_Mode = USART_Mode_Rx | USART_Mode_Tx;	//收发模式



  USART_Init(USART2, &USART_InitStructure); //初始化串口1

  USART_ITConfig(USART2, USART_IT_RXNE, ENABLE);//开启串口接受中断

  USART_Cmd(USART2, ENABLE);                    //使能串口1 



}











uint8_t Res;



void USART2_IRQHandler(void)                	//串口1中断服务程序

{

if(USART_GetITStatus(USART2, USART_IT_RXNE) != RESET)  //接收中断(接收到的数据必须是0x0d 0x0a结尾)

	{	

		Res=(uint8_t)USART_ReceiveData(USART2);	//读取接收到的数据	

		Receive_Sation_Data(Res);

  //OLED_ShowSignedNum(0,0,receive_data.data[0],4,16,1);

//	OLED_ShowSignedNum(0,16,receive_data.data[1],4,16,1);

//	OLED_ShowSignedNum(0,32,receive_data.data[2],4,16,1);

//	OLED_ShowSignedNum(0,48,receive_data.data[3],4,16,1);

	}   		 

 } 









void usart3_init(u32 bound){

  //GPIO端口设置

  GPIO_InitTypeDef GPIO_InitStructure;

	USART_InitTypeDef USART_InitStructure;

	NVIC_InitTypeDef NVIC_InitStructure;

	 

	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);	//使能USART1，GPIOA时钟

	RCC_APB1PeriphClockCmd(RCC_APB1Periph_USART3, ENABLE);



	//USART1_TX   GPIOA.9

  GPIO_InitStructure.GPIO_Pin = GPIO_Pin_10; //PA.9

  GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;

  GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF_PP;	//复用推挽输出

  GPIO_Init(GPIOB, &GPIO_InitStructure);//初始化GPIOA.9

   

  //USART1_RX	  GPIOA.10初始化

  GPIO_InitStructure.GPIO_Pin = GPIO_Pin_11;//PA10

  GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IN_FLOATING;//浮空输入

  GPIO_Init(GPIOB, &GPIO_InitStructure);//初始化GPIOA.10  



  //Usart1 NVIC 配置

  NVIC_InitStructure.NVIC_IRQChannel = USART3_IRQn;

	NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority=2 ;//抢占优先级3

	NVIC_InitStructure.NVIC_IRQChannelSubPriority = 2;		//子优先级3

	NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;			//IRQ通道使能

	NVIC_Init(&NVIC_InitStructure);	//根据指定的参数初始化VIC寄存器

  

   //USART 初始化设置



	USART_InitStructure.USART_BaudRate = bound;//串口波特率

	USART_InitStructure.USART_WordLength = USART_WordLength_8b;//字长为8位数据格式

	USART_InitStructure.USART_StopBits = USART_StopBits_1;//一个停止位

	USART_InitStructure.USART_Parity = USART_Parity_No;//无奇偶校验位

	USART_InitStructure.USART_HardwareFlowControl = USART_HardwareFlowControl_None;//无硬件数据流控制

	USART_InitStructure.USART_Mode = USART_Mode_Rx | USART_Mode_Tx;	//收发模式



  USART_Init(USART3, &USART_InitStructure); //初始化串口1

  USART_ITConfig(USART3, USART_IT_RXNE, ENABLE);//开启串口接受中断

  USART_Cmd(USART3, ENABLE);                    //使能串口1 



}



uint8_t receive_location;



//void USART3_IRQHandler(void)                	//串口1中断服务程序

//{

//	uint8_t Res1;

//if(USART_GetITStatus(USART3, USART_IT_RXNE) != RESET)  //接收中断(接收到的数据必须是0x0d 0x0a结尾)

//	{	

//		Res1=(uint8_t)USART_ReceiveData(USART3);	//读取接收到的数据

//    receive_location=Res1-0x30;

//		//Receive_Sation_Data(Res1);

//    OLED_ShowSignedNum(70,0	,receive_location,4,16,1);

//		OLED_Refresh();

//			//send_data_(&shuju_1,sizeof(shuju_1));

//		

//	}   		 

// } 





void uart4_init(u32 bound){

  //GPIO端口设置

  GPIO_InitTypeDef GPIO_InitStructure;

	USART_InitTypeDef USART_InitStructure;

	NVIC_InitTypeDef NVIC_InitStructure;

	 

	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOC, ENABLE);	//使能USART1，GPIOA时钟

	RCC_APB1PeriphClockCmd(RCC_APB1Periph_UART4, ENABLE);



	//USART1_TX   GPIOA.9

  GPIO_InitStructure.GPIO_Pin = GPIO_Pin_10; //PA.9

  GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;

  GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF_PP;	//复用推挽输出

  GPIO_Init(GPIOC, &GPIO_InitStructure);//初始化GPIOA.9

   

  //USART1_RX	  GPIOA.10初始化

  GPIO_InitStructure.GPIO_Pin = GPIO_Pin_11;//PA10

  GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IN_FLOATING;//浮空输入

  GPIO_Init(GPIOC, &GPIO_InitStructure);//初始化GPIOA.10  



  //Usart1 NVIC 配置

  NVIC_InitStructure.NVIC_IRQChannel = UART4_IRQn;

	NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority=2 ;//抢占优先级3

	NVIC_InitStructure.NVIC_IRQChannelSubPriority = 2;		//子优先级3

	NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;			//IRQ通道使能

	NVIC_Init(&NVIC_InitStructure);	//根据指定的参数初始化VIC寄存器

  

   //USART 初始化设置



	USART_InitStructure.USART_BaudRate = bound;//串口波特率

	USART_InitStructure.USART_WordLength = USART_WordLength_8b;//字长为8位数据格式

	USART_InitStructure.USART_StopBits = USART_StopBits_1;//一个停止位

	USART_InitStructure.USART_Parity = USART_Parity_No;//无奇偶校验位

	USART_InitStructure.USART_HardwareFlowControl = USART_HardwareFlowControl_None;//无硬件数据流控制

	USART_InitStructure.USART_Mode = USART_Mode_Rx | USART_Mode_Tx;	//收发模式



  USART_Init(UART4, &USART_InitStructure); //初始化串口1

  USART_ITConfig(UART4, USART_IT_RXNE, ENABLE);//开启串口接受中断

  USART_Cmd(UART4, ENABLE);                    //使能串口1 



}



u8 True_location[2] = {0};//储存坐标

int go_flag=0;



void UART4_IRQHandler(void)
{
    if(USART_GetITStatus(UART4, USART_IT_RXNE) != RESET)
    {
        uint8_t data = (uint8_t)USART_ReceiveData(UART4);
        wireless_rx_byte(data);
    }
}











void uart5_init(u32 bound){

  //GPIO端口设置

  GPIO_InitTypeDef GPIO_InitStructure;

	USART_InitTypeDef USART_InitStructure;

	NVIC_InitTypeDef NVIC_InitStructure;

	 

	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOC|RCC_APB2Periph_GPIOD, ENABLE);	//使能USART1，GPIOA时钟

	RCC_APB1PeriphClockCmd(RCC_APB1Periph_UART5, ENABLE);



	//USART1_TX   GPIOA.9

  GPIO_InitStructure.GPIO_Pin = GPIO_Pin_12; //PA.9

  GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;

  GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF_PP;	//复用推挽输出

  GPIO_Init(GPIOC, &GPIO_InitStructure);//初始化GPIOA.9

   

  //USART1_RX	  GPIOA.10初始化

  GPIO_InitStructure.GPIO_Pin = GPIO_Pin_2;//PA10

  GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IN_FLOATING;//浮空输入

  GPIO_Init(GPIOD, &GPIO_InitStructure);//初始化GPIOA.10  



  //Usart1 NVIC 配置

  NVIC_InitStructure.NVIC_IRQChannel = UART5_IRQn;

	NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority=2 ;//抢占优先级3

	NVIC_InitStructure.NVIC_IRQChannelSubPriority = 2;		//子优先级3

	NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;			//IRQ通道使能

	NVIC_Init(&NVIC_InitStructure);	//根据指定的参数初始化VIC寄存器

  

   //USART 初始化设置



	USART_InitStructure.USART_BaudRate = bound;//串口波特率

	USART_InitStructure.USART_WordLength = USART_WordLength_8b;//字长为8位数据格式

	USART_InitStructure.USART_StopBits = USART_StopBits_1;//一个停止位

	USART_InitStructure.USART_Parity = USART_Parity_No;//无奇偶校验位

	USART_InitStructure.USART_HardwareFlowControl = USART_HardwareFlowControl_None;//无硬件数据流控制

	USART_InitStructure.USART_Mode = USART_Mode_Rx | USART_Mode_Tx;	//收发模式



  USART_Init(UART5, &USART_InitStructure); //初始化串口1

  USART_ITConfig(UART5, USART_IT_RXNE, ENABLE);//开启串口接受中断

  USART_Cmd(UART5, ENABLE);                    //使能串口1 



}



u8 OpenMV_Rx_BUF[20]={0};



//void UART5_IRQHandler(void)

//{



//		static u8 Rebuf[20]={0};

//		static u8 i = 0;



//		if( USART_GetITStatus(UART5,USART_IT_RXNE)!=RESET )

//	{

//		Rebuf[i++] = USART_ReceiveData(UART5);

//		if(Rebuf[0] != 0x2c)

//				i = 0;

//		if((i==2)&&Rebuf[1] != 0x12)

//			  i = 0;



//			if(i>=10)

//			{

//				memcpy(OpenMV_Rx_BUF,Rebuf,i);

//				i = 0;

//			}

//			OLED_ShowSignedFloatNum(0,0,Rebuf[2],3,16,1);			

//			OLED_ShowSignedFloatNum(0,0,Rebuf[3],3,16,1);		

//			OLED_Refresh();

//			USART_ClearITPendingBit(UART5,USART_IT_RXNE);//清除中断标志



//	}

//}






















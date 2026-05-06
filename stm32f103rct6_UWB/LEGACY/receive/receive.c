#include "receive.h"

#include "usart2.h"


uint8_t len = 0;
pack_t receive_data;
pack_t receive_buff;
uint8_t receive_state = 0;

void Receive_Sation_Data(uint8_t data) //接收标签数据
{
	static int last_data;

	if (last_data == 0xff && data == 0x12)
	{
		receive_buff.header[0] = 0xff;
		len = 1;
 		receive_state = 0;
	}

	*(((uint8_t *)&receive_buff) + len) = data;	//将 data 写入 receive_buff 结构体的第 len 个字节处

	len++;

	if (len == sizeof(pack_t) - 1)
	{
		receive_state = 1;
		if (receive_buff.header[0] == 0xff && receive_buff.header[1] == 0x12 && receive_buff.w == 0xfd)
		{
			receive_data = receive_buff;
		}
	}
	last_data = data;
}


//具体参考CSDN

//https://blog.csdn.net/clz7812994/article/details/124109941?ops_request_misc=&request_id=&biz_id=102&utm_term=stm32%E4%B8%B2%E5%8F%A3%E5%8F%91%E9%80%81%E7%BB%93%E6%9E%84%E4%BD%93&utm_medium=distribute.pc_search_result.none-task-blog-2~all~sobaiduweb~default-3-124109941.142^v99^control&spm=1018.2226.3001.4187


void send_data_(shuju*shuju_1,u8 len)
{
	static u8 i=0;
	static u8 date=0;

			//(a & 0xffff0000) >> 16
	shuju_1->sj0 = 0xFF;  //帧头数据

  shuju_1->sj1 = receive_data.data[0];//高8位

  shuju_1->sj2 = receive_data.data[1];//高8位

  shuju_1->sj3 = receive_data.data[2];//高8位 

	shuju_1->sj4 = 0xFE;  //帧头数据


  for(i=0;i<len;i++) //使用sizeof计算结构体
  {
    //date = ((uint16_t *)&receive_data.data)+i; //从帧头开始 然后依次向下指向

   // USART_SendData(USART3,*(((uint16_t *)&receive_data.data)+i)); //发送一个字节

	date = *(((u8 *)&shuju_1->sj0)+i); //从帧头开始 然后依次向下指向

    USART_SendData(USART3,date); //发送一个字节

    while(USART_GetFlagStatus(USART3,USART_FLAG_TC)!= SET);

  }

}




















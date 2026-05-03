#include "sys.h"
#include "gy95.h"
#include "string.h"
#include "delay.h"

#define delay_count 20
#define delay_count2 100

uint16_t delay_t;
uint8_t td = 0;
float Yaw_start[10];
int flag3=0;
uint8_t raw_data[9];


void GY95_input_Int(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;
	
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);
    GPIO_InitStructure.GPIO_Pin = GY95_Int_GPIO_PIN;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IPU;
    GPIO_Init(GY95_GPIO_PORT, &GPIO_InitStructure);
}



void I2C_GY95_GPIO_Config(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;

    /* 使能与 I2C有关的时钟 */
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);

    /* PC2-I2C_SCL、PC0-I2C_SDA*/
    GPIO_InitStructure.GPIO_Pin = GY95_SCL_GPIO_PIN | GY95_SDA_GPIO_PIN;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_10MHz;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_Out_OD;
    GPIO_Init(GY95_GPIO_PORT, &GPIO_InitStructure);
    GPIO_SetBits(GY95_GPIO_PORT, GY95_SCL_GPIO_PIN | GY95_SDA_GPIO_PIN);
}

void delay_GY95_1us(u8 x) // 粗略延时
{
    u8 i = 1;
    x = i * x;
    while (x--)
        ;
}
////////IIC起始函数//////////
/*
IIC起始:当SCL处于高电平期间，SDA由高电平变成低电平出现一个下降沿，然后SCL拉低
*/
u8 I2C_GY95_Start(void)
{
    SDA_H();
    delay_GY95_1us(delay_count); // 延时保证时钟频率低于100K，以便从机识别
    SCL_H();
    delay_GY95_1us(delay_count); // 延时保证时钟频率低于100K，以便从机识别
    if (!SDA_read())
        return 0; // SDA线为低电平则总线忙,退出
    SDA_L();      // SCL处于高电平的时候，SDA拉低
    delay_GY95_1us(delay_count);
    if (SDA_read())
        return 0; // SDA线为高电平则总线出错,退出
    SCL_L();
    delay_GY95_1us(delay_count);
    return 1;
}
//**************************************
// IIC停止信号
/*
IIC停止:当SCL处于高电平期间，SDA由低电平变成高电平出现一个上升沿
*/
//**************************************
void I2C_GY95_Stop(void)
{
    SDA_L();
    delay_GY95_1us(delay_count);
    SCL_L();
    delay_GY95_1us(delay_count);
    SCL_H();
    delay_GY95_1us(delay_count);
    SDA_H(); // 当SCL处于高电平期间，SDA由低电平变成高电平             //延时
}
//**************************************
// IIC发送应答信号
// 入口参数:ack (0:ACK 1:NAK)
/*
应答：当从机接收到数据后，向主机发送一个低电平信号
先准备好SDA电平状态，在SCL高电平时，主机采样SDA
*/
//**************************************
void I2C_GY95_SendACK(u8 i)
{
    if (1 == i)
        SDA_H(); // 准备好SDA电平状态，不应答
    else
        SDA_L();            // 准备好SDA电平状态，应答
    SCL_H();                // 拉高时钟线
    delay_GY95_1us(delay_count); // 延时
    SCL_L();                // 拉低时钟线
    delay_GY95_1us(delay_count);
}
///////等待从机应答////////
/*
当本机(主机)发送了一个数据后，等待从机应答
先释放SDA，让从机使用，然后采集SDA状态
*/
/////////////////
u8 I2C_GY95_WaitAck(void) // 返回为:=1有ACK,=0无ACK
{
    uint16_t i = 0;
    SDA_H();           // 释放SDA
    SCL_H();           // SCL拉高进行采样
    while (SDA_read()) // 等待SDA拉低
    {
        i++;          // 等待计数
        if (i == 500) // 超时跳出循环
            break;
    }
    if (SDA_read()) // 再次判断SDA是否拉低
    {
        SCL_L();
        return RESET; // 从机应答失败，返回0
    }
    delay_GY95_1us(delay_count); // 延时保证时钟频率，
    SCL_L();
    delay_GY95_1us(delay_count); // 延时保证时钟频率，
    return SET;             // 从机应答成功，返回1
}

//**************************************
// 向IIC总线发送一个字节数据
/*
一个字节8bit,当SCL低电平时，准备好SDA，SCL高电平时，从机采样SDA
*/
//**************************************
void I2C_GY95_SendByte(u8 dat)
{
    u8 i;
    SCL_L();                // SCL拉低，给SDA准备
    for (i = 0; i < 8; i++) // 8位计数器
    {
        if (dat & 0x80) // SDA准备
            SDA_H();
        else
            SDA_L();
        SCL_H(); // 拉高时钟，给从机采样

        delay_GY95_1us(delay_count); // 延时保持IIC时钟频率，也是给从机采样有充足时间
        SCL_L();                // 拉低时钟，给SDA准备

        delay_GY95_1us(delay_count); // 延时保持IIC时钟频率
        dat <<= 1;              // 移出数据的最高位
    }
}
//**************************************
// 从IIC总线接收一个字节数据
//**************************************
u8 I2C_GY95_RecvByte()
{
    u8 i;
    u8 dat = 0;
    SDA_H();                // 释放SDA，给从机使用
    delay_GY95_1us(1);           // 延时给从机准备SDA时间
    for (i = 0; i < 8; i++) // 8位计数器
    {
        dat <<= 1;

        SCL_H(); // 拉高时钟线，采样从机SDA

        delay_GY95_1us(delay_count);
        if (SDA_read()) // 读数据
            dat |= 0x01;

        SCL_L(); // 拉低时钟线，处理接收到的数据

        delay_GY95_1us(delay_count); // 延时给从机准备SDA时间
    }
    return dat;
}

//**************************************
// 向IIC设备写入一个字节数据
//**************************************
u8 Single_WriteI2C_byte(u8 Slave_Address, u8 REG_Address, u8 data)
{
    if (I2C_GY95_Start() == 0) // 起始信号
    {
        I2C_GY95_Stop();
        return RESET;
    }

    I2C_GY95_SendByte(Slave_Address); // 发送设备地址+写信号
    if (!I2C_GY95_WaitAck())
    {
        I2C_GY95_Stop();
        return RESET;
    }
    delay_GY95_1us(delay_count);
    I2C_GY95_SendByte(REG_Address); // 内部寄存器地址，
    if (!I2C_GY95_WaitAck())
    {
        I2C_GY95_Stop();
        return RESET;
    }

    I2C_GY95_SendByte(data); // 内部寄存器数据，
    if (!I2C_GY95_WaitAck())
    {
        I2C_GY95_Stop();
        return RESET;
    }

    I2C_GY95_Stop(); // 发送停止信号

    return SET;
}
//**************************************
// 从IIC设备读取一个字节数据
//**************************************
u8 Single_ReadI2C(u8 Slave_Address, u8 REG_Address, u8 *REG_data, u8 length)
{
    if (I2C_GY95_Start() == 0) // 起始信号
    {
        I2C_GY95_Stop();
        return RESET;
    }

    I2C_GY95_SendByte(Slave_Address); // 发送设备地址+写信号
    if (!I2C_GY95_WaitAck())
    {
        I2C_GY95_Stop();
        return RESET;
    }
    delay_GY95_1us(delay_count);
    I2C_GY95_SendByte(REG_Address); // 发送存储单元地址
    if (!I2C_GY95_WaitAck())
    {
        I2C_GY95_Stop();
        return RESET;
    }

    if (I2C_GY95_Start() == 0) // 起始信号
    {
        I2C_GY95_Stop();
        return RESET;
    }

    I2C_GY95_SendByte(Slave_Address + 1); // 发送设备地址+读信号
    if (!I2C_GY95_WaitAck())
    {
        I2C_GY95_Stop();
        return RESET;
    }
    delay_GY95_1us(delay_count2);
    while (length - 1)
    {
        *REG_data++ = I2C_GY95_RecvByte(); // 读出寄存器数据
        I2C_GY95_SendACK(0);               // 应答

        length--;
    }
    *REG_data = I2C_GY95_RecvByte();
    I2C_GY95_SendACK(1); // 发送停止传输信号
    I2C_GY95_Stop();     // 停止信号
    return SET;
}

/**********************************************************
* @funcName ：Gy_Init
* @brief    ：初始化GY95-T陀螺仪
* @param    ：void
* @retval   ：void
* @details  ：设置陀螺仪的采样率和初始化参数
************************************************************/
void Gy_Init(void)
{
    delay_ms(300); // 等待陀螺仪稳定
    td = 2; // 设置采样率参数
    Single_WriteI2C_byte(0xa4, 0x02, 2); // 向陀螺仪写入采样率配置
    
    // 根据采样率参数设置对应的延迟时间
    switch (td)
    {
    case 0:
        delay_t = 100; // 最低采样率，最大延迟
        break;
    case 1:
        delay_t = 20; // 中等采样率
        break;
    case 2:
        delay_t = 10; // 较高采样率
        break;
    case 3:
        delay_t = 5; // 最高采样率，最小延迟
        break;
    }
}

/**********************************************************
* @funcName ：GY95_start
* @brief    ：启动GY95-T陀螺仪并获取初始偏航角
* @param    ：void
* @retval   ：float - 初始偏航角值
* @details  ：读取陀螺仪初始偏航角并存储为参考值
************************************************************/
float GY95_start(void)
{
	int i=0;
	// 读取陀螺仪偏航角数据，仅在首次调用时执行
	if (Single_ReadI2C(0xa4, 0x18, raw_data, 2)&&flag3==0)
    {
		// 连续读取10次偏航角数据
		for(i=0;i<10;i++)
		{
		  memcpy(&My_GY95, raw_data, 2); // 将读取的数据复制到My_GY95结构体
        Param.Yaw = (float)My_GY95.yaw / 100.0f; // 转换为浮点数角度值（度）
			Yaw_start[i] = Param.Yaw; // 存储每次读取的偏航角值
		}
		flag3 = 1; // 设置标志位，避免重复初始化
    }
		return Yaw_start[0]; // 返回第一次读取的偏航角作为初始值
}

/**********************************************************
* @funcName ：GY95_now
* @brief    ：获取当前偏航角（0-360度范围）
* @param    ：void
* @retval   ：float - 当前偏航角值（0-360度）
* @details  ：计算当前偏航角与初始偏航角的差值，转换为0-360度范围
************************************************************/
float GY95_now(void)
{
	float gy95_now;
	// 计算当前偏航角与初始偏航角的差值
	float yaw_diff = Param.Yaw - GY95_start();
	
	// 根据差值计算0-360度范围内的偏航角
	if(yaw_diff <= 0)
	{
		// 差值为负，加上360度转换为正角度
		gy95_now = 360 + yaw_diff;
	}
	else
	{
		// 差值为正，直接使用
		gy95_now = yaw_diff;
	}
	
	return gy95_now;
}

/**********************************************************
* @funcName ：GY95_now_180
* @brief    ：获取当前偏航角（-180到180度范围）
* @param    ：void
* @retval   ：float - 当前偏航角值（-180到180度）
* @details  ：计算当前偏航角与初始偏航角的差值，转换为-180到180度范围
************************************************************/
float GY95_now_180(void)
{
	float gy95_now;
	// 计算当前偏航角与初始偏航角的差值
	float yaw_diff = Param.Yaw - GY95_start();
	
	// 根据差值计算-180到180度范围内的偏航角
	if(yaw_diff <= -180)
	{
		// 差值小于-180度，加上360度转换为正值
		gy95_now = 360 + yaw_diff;
	}
	else if(yaw_diff >= 180)
	{
		// 差值大于180度，减去360度转换为负值
		gy95_now = -(360 - yaw_diff);
	}
	else 
	{
		// 差值在-180到180度范围内，直接使用
		gy95_now = yaw_diff;
	}
	
	return gy95_now;
}










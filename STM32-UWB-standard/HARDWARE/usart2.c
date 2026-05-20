/*
 * ============================================================================
 * 文件名：usart2.c
 * ============================================================================
 * 【文件功能】USART2 串口驱动，提供中断驱动的接收和阻塞式发送功能
 * 【在系统中的角色】
 *   本文件提供调试串口功能，用于输出调试信息和接收命令。
 *   USART2 挂在 APB1 总线上（42MHz），通过 PA2(TX)/PA3(RX) 连接外部。
 *   接收使用 256 字节环形缓冲区 + 中断驱动，避免数据丢失。
 * 【核心函数】
 *   1. USART2_Init()       — 初始化 USART2（波特率可配置）
 *   2. USART2_SendData()   — 阻塞式发送数据（等待每字节发送完成）
 *   3. USART2_IRQHandler() — 接收中断，将数据存入环形缓冲区
 *   4. USART2_GetRxCount() — 查询接收缓冲区中的数据量
 *   5. USART2_ReadByte()   — 从缓冲区读取一个字节
 * 【环形缓冲区原理】
 *   head = 写入位置（中断中更新）
 *   tail = 读取位置（主循环中更新）
 *   缓冲区满时 head+1 == tail，此时丢弃新数据（不阻塞中断）
 * ============================================================================
 */
#include "usart2.h"

/* 环形缓冲区配置 */
#define UART2_RX_BUF_SIZE 256
static uint8_t uart2_rx_buf[UART2_RX_BUF_SIZE];
static volatile uint16_t uart2_rx_head = 0;
static volatile uint16_t uart2_rx_tail = 0;

/*
 * 【函数】USART2_Init
 * 【功能】初始化 USART2 外设
 * 【参数】baudrate — 波特率（如 115200、9600）
 * 【配置】8 位数据，无校验，1 位停止位，无流控，收发模式
 * 【中断】使能 RXNE 中断（收到一个字节就触发），抢占优先级 1
 */
void USART2_Init(uint32_t baudrate)
{
    USART_InitTypeDef USART_InitStructure;
    NVIC_InitTypeDef NVIC_InitStructure;

    RCC_APB1PeriphClockCmd(RCC_APB1Periph_USART2, ENABLE);

    USART_InitStructure.USART_BaudRate = baudrate;
    USART_InitStructure.USART_WordLength = USART_WordLength_8b;
    USART_InitStructure.USART_StopBits = USART_StopBits_1;
    USART_InitStructure.USART_Parity = USART_Parity_No;
    USART_InitStructure.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    USART_InitStructure.USART_Mode = USART_Mode_Rx | USART_Mode_Tx;
    USART_Init(USART2, &USART_InitStructure);

    USART_Cmd(USART2, ENABLE);
    USART_ClearFlag(USART2, USART_FLAG_TC);     /* 清除发送完成标志 */

    /* 使能接收中断（RXNE：接收数据寄存器非空） */
    USART_ITConfig(USART2, USART_IT_RXNE, ENABLE);

    /* 配置 NVIC：USART2 中断优先级 */
    NVIC_InitStructure.NVIC_IRQChannel = USART2_IRQn;
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 1;
    NVIC_InitStructure.NVIC_IRQChannelSubPriority = 0;
    NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
    NVIC_Init(&NVIC_InitStructure);
}

/*
 * 【函数】USART2_SendData
 * 【功能】阻塞式发送数据（逐字节等待 TXE 标志位）
 * 【参数】data — 数据指针，len — 数据长度
 * 【注意】发送完成后等待 TC（发送完成）标志位，确保最后一个字节也发完了
 */
void USART2_SendData(uint8_t *data, uint16_t len)
{
    uint16_t i;
    for (i = 0; i < len; i++)
    {
        while (USART_GetFlagStatus(USART2, USART_FLAG_TXE) == RESET);  /* 等待发送缓冲区空 */
        USART_SendData(USART2, data[i]);
    }
    while (USART_GetFlagStatus(USART2, USART_FLAG_TC) == RESET);       /* 等待最后一字节发完 */
}

/*
 * 【函数】USART2_IRQHandler
 * 【功能】USART2 接收中断服务函数
 * 【触发条件】每收到一个字节触发一次 RXNE 中断
 * 【处理】将数据存入环形缓冲区（head 指针前移）
 * 【溢出处理】如果缓冲区满（next == tail），丢弃新数据，不阻塞中断
 */
void USART2_IRQHandler(void)
{
    if (USART_GetITStatus(USART2, USART_IT_RXNE) != RESET)
    {
        uint8_t data = USART_ReceiveData(USART2);                  /* 读取数据（同时清除 RXNE） */
        uint16_t next = (uart2_rx_head + 1) % UART2_RX_BUF_SIZE;  /* 计算下一个写入位置 */
        if (next != uart2_rx_tail)                                  /* 缓冲区未满 */
        {
            uart2_rx_buf[uart2_rx_head] = data;                    /* 写入数据 */
            uart2_rx_head = next;                                   /* 更新写指针 */
        }
        /* 缓冲区满时丢弃数据（不更新 head，新数据被丢弃） */
        USART_ClearITPendingBit(USART2, USART_IT_RXNE);            /* 清除中断标志 */
    }
}

/*
 * 【函数】USART2_GetRxCount
 * 【功能】查询接收缓冲区中待读取的数据字节数
 * 【返回】缓冲区中的字节数（0 = 空）
 */
int USART2_GetRxCount(void)
{
    return (uart2_rx_head - uart2_rx_tail + UART2_RX_BUF_SIZE) % UART2_RX_BUF_SIZE;
}

/*
 * 【函数】USART2_ReadByte
 * 【功能】从接收缓冲区读取一个字节
 * 【返回】读取到的字节；如果缓冲区为空，返回 0
 * 【注意】调用前应先用 USART2_GetRxCount() 检查是否有数据
 */
uint8_t USART2_ReadByte(void)
{
    uint8_t data = 0;
    if (uart2_rx_head != uart2_rx_tail)         /* 缓冲区非空 */
    {
        data = uart2_rx_buf[uart2_rx_tail];     /* 读取数据 */
        uart2_rx_tail = (uart2_rx_tail + 1) % UART2_RX_BUF_SIZE;  /* 更新读指针 */
    }
    return data;
}

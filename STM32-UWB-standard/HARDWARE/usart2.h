/*
 * ============================================================================
 * 文件名：usart2.h
 * ============================================================================
 * 【文件功能】USART2 串口头文件，声明串口初始化、发送和接收接口
 * 【在系统中的角色】提供调试串口能力，用于输出调试信息
 * 【关键接口】
 *   - USART2_Init()       — 初始化 USART2（指定波特率）
 *   - USART2_SendData()   — 阻塞式发送数据
 *   - USART2_GetRxCount() — 查询接收缓冲区数据量
 *   - USART2_ReadByte()   — 从缓冲区读取一个字节
 * ============================================================================
 */
#ifndef __USART2_H
#define __USART2_H

#include "stm32f4xx.h"

void USART2_Init(uint32_t baudrate);
void USART2_SendData(uint8_t *data, uint16_t len);
int  USART2_GetRxCount(void);
uint8_t USART2_ReadByte(void);

#endif

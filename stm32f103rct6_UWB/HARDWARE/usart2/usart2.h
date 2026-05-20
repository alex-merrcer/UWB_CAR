/*
 * ============================================================================
 * 文件名：usart2.h
 * ============================================================================
 * 【文件功能】多串口初始化与基础收发接口定义
 * 【在系统中的角色】
 *   被 telemetry.c 和 wireless.c 包含，提供串口通信能力。
 *   当前系统使用 4 个串口，各有不同用途：
 *   - USART2：调试遥测与标定命令（PA2=TX, PA3=RX）
 *   - USART3：TMC2209 驱动配置（PB10=TX, PB11=RX）
 *   - UART4：无线导航命令（PC10=TX, PC11=RX）
 *   - UART5：预留扩展口（PC12=TX, PD2=RX）
 * 【核心接口】
 *   - usart2_init()       — 初始化 USART2（带接收中断）
 *   - usart2_write_byte() — 发送单字节
 *   - usart2_write_bytes() — 发送多字节
 *   - usart2_write_string() — 发送字符串
 * ============================================================================
 */
#ifndef __USART2_H
#define __USART2_H

#include "sys.h"

void usart2_init(u32 bound);    /* 初始化 USART2（带接收中断） */
void usart3_init(u32 bound);    /* 初始化 USART3（仅发送） */
void uart4_init(u32 bound);     /* 初始化 UART4（带接收中断） */
void uart5_init(u32 bound);     /* 初始化 UART5（仅发送） */
void usart2_write_byte(uint8_t data);              /* 发送单字节 */
void usart2_write_bytes(const uint8_t *data, uint16_t len); /* 发送多字节 */
void usart2_write_string(const char *text);        /* 发送字符串 */

#endif

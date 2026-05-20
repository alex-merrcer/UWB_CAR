/*
 * ============================================================================
 * 文件名：wireless.h
 * ============================================================================
 * 【文件功能】无线导航命令解析接口定义
 * 【在系统中的角色】
 *   被 usart2.c 的 UART4 接收中断调用，解析上位机/遥控器下发的导航命令。
 *   解析结果通过 wireless_fetch_command() 供 mission_manager 消费。
 * 【通信方式】
 *   UART4（PC10=TX, PC11=RX），115200bps
 *   UART4 RX 中断 → wireless_rx_byte() → 帧状态机解析
 * 【帧格式】
 *   [0xAA][LEN][CMD][PAYLOAD...][CHK]
 *   - 0xAA：帧头（固定标识）
 *   - LEN：负载长度（不含帧头、LEN 和 CHK）
 *   - CMD：命令 ID
 *   - PAYLOAD：命令参数
 *   - CHK：累加和校验（帧头到倒数第二字节之和）
 * 【支持的命令】
 *   NAV_CMD_SET_TARGET      — 单点导航（坐标 cm → m）
 *   NAV_CMD_EMERGENCY_STOP  — 急停
 *   NAV_CMD_RETURN_ORIGIN   — 返回原点
 *   NAV_CMD_SET_ROUTE       — 多点航线下发
 * 【核心接口】
 *   - wireless_init()         — 初始化接收状态机
 *   - wireless_rx_byte()      — 逐字节接收（中断调用）
 *   - wireless_process()      — 帧解析（主循环调用）
 *   - wireless_fetch_command() — 消费解析后的命令
 * ============================================================================
 */
#ifndef __WIRELESS_H
#define __WIRELESS_H

#include "nav_types.h"

void wireless_init(void);       /* 初始化无线接收状态机 */
void wireless_rx_byte(uint8_t data);  /* 逐字节接收（UART4 中断调用） */
void wireless_process(uint32_t now_ms);  /* 帧解析与命令生成（主循环调用） */
uint8_t wireless_fetch_command(NavCommand *command);  /* 消费解析后的命令 */

#endif

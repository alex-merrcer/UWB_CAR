/*
 * ============================================================================
 * 文件名：can.h
 * ============================================================================
 * 【文件功能】CAN1 发送与接收接口定义
 * 【在系统中的角色】
 *   被 uwb_can.c 和 main.c 包含，提供 CAN 帧收发能力。
 *   接收中断自动调用 uwb_can_rx_frame() 解析 UWB 数据。
 * 【核心接口】
 *   - can_send_std()    — 发送标准 CAN 帧（带超时等待）
 *   - CAN_t 结构体      — 缓存最近一帧收发数据
 * 【CAN 通信参数】
 *   波特率：500Kbps
 *   帧格式：标准帧（11 位 ID）
 *   接收：FIFO0 中断接收
 * ============================================================================
 */
#ifndef __CAN_H
#define __CAN_H

#include "board.h"

/*
 * 【结构体】CAN_t — CAN 运行时上下文
 * 【字段说明】
 *   rx_msg        — 最近接收的帧缓存
 *   tx_msg        — 待发送的帧缓存
 *   rx_frame_flag — 接收标志（1=有新帧待处理）
 */
typedef struct
{
    __IO CanRxMsg rx_msg;       /* 接收帧缓存 */
    __IO CanTxMsg tx_msg;       /* 发送帧缓存 */
    __IO uint8_t rx_frame_flag; /* 接收标志 */
} CAN_t;

extern __IO CAN_t can;

/*
 * 【函数】can_send_std
 * 【功能】发送一个标准 CAN 数据帧
 * 【参数】std_id — 标准帧 ID，data — 数据指针，len — 数据长度（最大 8）
 * 【返回】1=成功，0=失败（无空闲邮箱或超时）
 */
uint8_t can_send_std(uint16_t std_id, const uint8_t *data, uint8_t len);

#endif

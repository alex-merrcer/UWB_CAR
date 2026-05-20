/*
 * ============================================================================
 * 文件名：can.h
 * ============================================================================
 * 【文件功能】CAN1 驱动头文件，声明 CAN1 初始化、发送和接收回调接口
 * 【在系统中的角色】被 dw_main.c 包含，用于发送 UWB 测距数据和坐标数据
 * 【关键接口】
 *   - CAN1_Init()       — 初始化 CAN1（500Kbps）
 *   - CAN1_SendData()   — 发送一帧 CAN 数据（标准帧，最多 8 字节）
 *   - CAN1_RxCallback() — 接收回调（weak，可在其他文件中覆盖）
 * ============================================================================
 */
#ifndef __CAN_H
#define __CAN_H

#include "stm32f4xx.h"

void CAN1_Init(void);
uint8_t CAN1_SendData(uint32_t id, uint8_t *data, uint8_t len);
void CAN1_RxCallback(CanRxMsg *msg);

#endif

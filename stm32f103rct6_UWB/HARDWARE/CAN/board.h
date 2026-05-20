/*
 * ============================================================================
 * 文件名：board.h
 * ============================================================================
 * 【文件功能】板级初始化接口定义
 * 【在系统中的角色】
 *   被 main.c 包含，在系统启动时完成底层硬件初始化。
 *   调用链：main() → board_init() → nvic_init() + clock_init() + can_init()
 * 【核心接口】
 *   - board_init() — 按固定顺序完成所有板级初始化
 *   - nvic_init()  — 配置 NVIC 中断优先级分组
 *   - clock_init() — 使能 GPIO/AFIO/CAN1 时钟
 *   - can_init()   — 初始化 CAN1 引脚和控制器
 * ============================================================================
 */
#ifndef __BOARD_H
#define __BOARD_H

#include "stm32f10x.h"

void nvic_init(void);     /* 配置 NVIC 中断优先级分组 */
void clock_init(void);    /* 使能 GPIO/AFIO/CAN1 时钟 */
void can_init(void);      /* 初始化 CAN1 引脚和控制器 */
void board_init(void);    /* 板级初始化总入口 */

#endif

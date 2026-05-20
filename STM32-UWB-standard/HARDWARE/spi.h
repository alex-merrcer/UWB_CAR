/*
 * ============================================================================
 * 文件名：spi.h
 * ============================================================================
 * 【文件功能】SPI1 驱动头文件，声明 SPI1 初始化和读写接口
 * 【在系统中的角色】被 deca_spi.c、port.c 等模块包含，提供 SPI 通信能力
 * 【关键接口】
 *   - SPI1_Init()           — 初始化 SPI1 外设
 *   - SPI1_SetSlowRate()    — 切换慢速（2.625MHz，DW1000 初始化用）
 *   - SPI1_SetFastRate()    — 切换快速（21MHz，正常通信用）
 *   - SPI1_ReadWriteByte()  — 全双工读写一个字节
 * ============================================================================
 */
#ifndef __SPI_H
#define __SPI_H

#include "stm32f4xx.h"

void SPI1_Init(void);
void SPI1_SetSlowRate(void);
void SPI1_SetFastRate(void);
uint8_t SPI1_ReadWriteByte(uint8_t txdata);

#endif

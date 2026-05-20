/*
 * ============================================================================
 * 文件名：deca_spi.h
 * ============================================================================
 * 【文件功能】SPI 通信接口的头文件，声明 openspi/closespi 函数
 * 【说明】writetospi/readfromspi 的声明在 Decawave 官方的 deca_device_api.h 中
 *        本文件仅补充 openspi/closespi 接口
 * 【版权】Decawave 官方文件
 * ============================================================================
 */
#ifndef _DECA_SPI_H_
#define _DECA_SPI_H_

#ifdef __cplusplus
extern "C" {
#endif

#include "deca_types.h"

/* SPI 头部最大长度（字节），DW1000 的 SPI 头部最长 3 字节 */
#define DECA_MAX_SPI_HEADER_LENGTH      (3)

/* LCD 支持开关（本项目中未使用 LCD，保留兼容性） */
#define EVB1000_LCD_SUPPORT				(1)

/*
 * 【函数】openspi
 * 【功能】打开/初始化 SPI 设备
 * 【返回】0 成功，-1 失败
 * 【说明】STM32 中 SPI 已在 spi.c 中初始化，此函数为空实现
 */
int openspi(void);

/*
 * 【函数】closespi
 * 【功能】关闭 SPI 设备
 * 【返回】0 成功，-1 失败
 * 【说明】STM32 中 SPI 始终保持开启，此函数为空实现
 */
int closespi(void);

#ifdef __cplusplus
}
#endif

#endif /* _DECA_SPI_H_ */

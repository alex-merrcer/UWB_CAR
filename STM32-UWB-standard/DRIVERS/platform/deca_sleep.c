/*
 * ============================================================================
 * 文件名：deca_sleep.c
 * ============================================================================
 * 【文件功能】延时适配层，将 Decawave 驱动的延时调用映射到 STM32 的 delay_ms()
 * 【在系统中的角色】Decawave 官方驱动 deca_device.c 调用 deca_sleep() 实现延时
 * 【说明】简单的适配器模式，deca_sleep() 内部调用 port.c 中的 Sleep() → delay_ms()
 * 【版权】Decawave 官方文件
 * ============================================================================
 */

#include "deca_device_api.h"
#include "sleep.h"
#include "port.h"

/* Wrapper function to be used by decadriver. Declared in deca_device_api.h */
__INLINE void deca_sleep(unsigned int time_ms)
{
	Sleep(time_ms);
}


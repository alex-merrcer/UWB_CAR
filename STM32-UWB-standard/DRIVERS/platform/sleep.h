/*
 * ============================================================================
 * 文件名：sleep.h
 * ============================================================================
 * 【文件功能】延时函数声明，供 Decawave 官方驱动使用
 * 【说明】sleep_ms() 的实现在 deca_sleep.c 中，映射到 STM32 的 delay_ms()
 * 【版权】Decawave 官方文件
 * ============================================================================
 */

#ifndef _SLEEP_H_
#define _SLEEP_H_

#ifdef __cplusplus
extern "C" {
#endif

/*! ------------------------------------------------------------------------------------------------------------------
 * Function: sleep_ms()
 *
 * Wait for a given amount of time.
 * /!\ This implementation is designed for a single threaded application and is blocking.
 *
 * param  time_ms  time to wait in milliseconds
 */
void sleep_ms(unsigned int time_ms);

#ifdef __cplusplus
}
#endif

#endif /* _SLEEP_H_ */

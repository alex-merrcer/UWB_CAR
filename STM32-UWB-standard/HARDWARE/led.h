/*
 * ============================================================================
 * 文件名：led.h
 * ============================================================================
 * 【文件功能】LED 驱动头文件，定义 LED 编号枚举和控制函数声明
 * 【在系统中的角色】被 dw_main.c、port.c 等模块包含，用于状态指示
 * 【LED 编号】LED1=PA15, LED2=PB4, LED3=PB3, LED_ALL=全部
 * 【关键接口】
 *   - LED_On()     — 点亮（低电平）
 *   - LED_Off()    — 熄灭（高电平）
 *   - LED_Toggle() — 翻转状态
 * ============================================================================
 */
#ifndef __LED_H
#define __LED_H

/* LED 编号枚举 */
typedef enum { LED1, LED2, LED3, LED_ALL } Led_TypeDef;

void LED_On(Led_TypeDef led);
void LED_Off(Led_TypeDef led);
void LED_Toggle(Led_TypeDef led);

/* 小写别名（向后兼容） */
#define led_on(x)    LED_On(x)
#define led_off(x)   LED_Off(x)
#define led_toggle(x) LED_Toggle(x)

#endif

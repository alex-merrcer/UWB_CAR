/*
 * ============================================================================
 * 文件名：led.c
 * ============================================================================
 * 【文件功能】LED 指示灯控制函数（点亮、熄灭、翻转）
 * 【在系统中的角色】
 *   LED 是最简单的调试工具，用于直观显示系统状态。
 *   调用链：dw_main.c / port.c → LED_On/Off/Toggle() → GPIO 引脚
 * 【LED 硬件连接】
 *   LED1 = PA15（推挽输出，低电平点亮）
 *   LED2 = PB4
 *   LED3 = PB3
 * 【典型用法】
 *   - 初始化失败：LED_On(LED_ALL) 全亮
 *   - 正常运行：LED_Toggle(LED1) 闪烁
 *   - 测距正常：LED_On(LED2) 常亮
 * 【核心函数】
 *   1. LED_On()     — 点亮指定 LED（拉低引脚）
 *   2. LED_Off()    — 熄灭指定 LED（拉高引脚）
 *   3. LED_Toggle() — 翻转指定 LED 状态
 * ============================================================================
 */
#include "led.h"
#include "gpio.h"

/*
 * 【函数】LED_On
 * 【功能】点亮指定 LED（低电平点亮）
 * 【参数】led — LED1, LED2, LED3, 或 LED_ALL
 */
void LED_On(Led_TypeDef led)
{
    switch (led)
    {
        case LED1: GPIO_ResetBits(LED1_GPIO_Port, LED1_Pin); break;
        case LED2: GPIO_ResetBits(LED2_GPIO_Port, LED2_Pin); break;
        case LED3: GPIO_ResetBits(LED3_GPIO_Port, LED3_Pin); break;
        case LED_ALL:
            GPIO_ResetBits(LED1_GPIO_Port, LED1_Pin);
            GPIO_ResetBits(LED2_GPIO_Port, LED2_Pin);
            GPIO_ResetBits(LED3_GPIO_Port, LED3_Pin);
            break;
        default: break;
    }
}

/*
 * 【函数】LED_Off
 * 【功能】熄灭指定 LED（高电平熄灭）
 * 【参数】led — LED1, LED2, LED3, 或 LED_ALL
 */
void LED_Off(Led_TypeDef led)
{
    switch (led)
    {
        case LED1: GPIO_SetBits(LED1_GPIO_Port, LED1_Pin); break;
        case LED2: GPIO_SetBits(LED2_GPIO_Port, LED2_Pin); break;
        case LED3: GPIO_SetBits(LED3_GPIO_Port, LED3_Pin); break;
        case LED_ALL:
            GPIO_SetBits(LED1_GPIO_Port, LED1_Pin);
            GPIO_SetBits(LED2_GPIO_Port, LED2_Pin);
            GPIO_SetBits(LED3_GPIO_Port, LED3_Pin);
            break;
        default: break;
    }
}

/*
 * 【函数】LED_Toggle
 * 【功能】翻转指定 LED 的状态（亮→灭，灭→亮）
 * 【参数】led — LED1, LED2, LED3, 或 LED_ALL
 * 【用途】主循环中调用可实现 LED 闪烁，指示系统正在运行
 */
void LED_Toggle(Led_TypeDef led)
{
    switch (led)
    {
        case LED1: GPIO_ToggleBits(LED1_GPIO_Port, LED1_Pin); break;
        case LED2: GPIO_ToggleBits(LED2_GPIO_Port, LED2_Pin); break;
        case LED3: GPIO_ToggleBits(LED3_GPIO_Port, LED3_Pin); break;
        case LED_ALL:
            GPIO_ToggleBits(LED1_GPIO_Port, LED1_Pin);
            GPIO_ToggleBits(LED2_GPIO_Port, LED2_Pin);
            GPIO_ToggleBits(LED3_GPIO_Port, LED3_Pin);
            break;
        default: break;
    }
}

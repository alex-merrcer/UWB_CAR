#include "led.h"
#include "gpio.h"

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

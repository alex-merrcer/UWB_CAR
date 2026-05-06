#include "stm32f4xx.h"
#include "delay.h"
#include "sys.h"
#include "gpio.h"
#include "spi.h"
#include "usart2.h"
#include "i2c.h"
#include "iwdg.h"
#include "can.h"
#include "led.h"
#include "port.h"
#include "instance.h"

#ifdef ULM1
#include "ssd1306.h"
#endif

extern void dw_main(void);

static void SystemClock_Config(void);

int main(void)
{
    /* System clock: HSE 8MHz -> PLL -> 168MHz */
    SystemClock_Config();

    /* NVIC priority group */
    NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);

    /* SysTick is the only 1ms system time base. */
    SysTick_Config(SystemCoreClock / 1000);

    /* Delay init uses DWT and does not touch SysTick. */
    delay_init((u8)(SystemCoreClock / 1000000U));

    /* Peripheral init */
    GPIO_Configuration();
    SPI1_Init();
    USART2_Init(115200);
    I2C1_Init();
    IWDG_Configuration();
    CAN1_Init();

    /* LED off */
    LED_Off(LED_ALL);

#ifdef ULM1
    SSD1306_Init();
#endif

    /* Setup DW1000 reset IRQ */
    setup_DW1000RSTnIRQ(0);

    /* Enter UWB main loop */
    dw_main();

    while (1)
    {
    }
}

static void SystemClock_Config(void)
{
    RCC_DeInit();

    /* Enable HSE */
    RCC_HSEConfig(RCC_HSE_ON);
    if (RCC_WaitForHSEStartUp() != SUCCESS)
    {
        /* HSE failed, stay here */
        while (1);
    }

    /* Configure Flash: 5 wait states for 168MHz */
    FLASH_SetLatency(FLASH_Latency_5);
    FLASH_PrefetchBufferCmd(ENABLE);
    FLASH_InstructionCacheCmd(ENABLE);
    FLASH_DataCacheCmd(ENABLE);

    /* AHB prescaler = 1, APB1 prescaler = 4, APB2 prescaler = 2 */
    RCC_HCLKConfig(RCC_SYSCLK_Div1);
    RCC_PCLK1Config(RCC_HCLK_Div4);
    RCC_PCLK2Config(RCC_HCLK_Div2);

    /* PLL: HSE/8 * 336 / 2 = 168MHz */
    RCC_PLLConfig(RCC_PLLSource_HSE, 8, 336, 2, 7);
    RCC_PLLCmd(ENABLE);

    /* Wait for PLL ready */
    while (RCC_GetFlagStatus(RCC_FLAG_PLLRDY) == RESET);

    /* Switch SYSCLK to PLL */
    RCC_SYSCLKConfig(RCC_SYSCLKSource_PLLCLK);
    while (RCC_GetSYSCLKSource() != 0x08);

    SystemCoreClockUpdate();
}

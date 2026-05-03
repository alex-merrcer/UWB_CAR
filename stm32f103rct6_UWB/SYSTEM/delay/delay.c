#include "delay.h"
#include "sys.h"

static u8  fac_us=0;
static u16 fac_ms=0;

/* Global millisecond counter */
volatile uint32_t g_millis_count = 0;

/* SysTick interrupt handler — increments global millis counter */
void SysTick_Handler(void)
{
    g_millis_count++;
}

/* Get current millisecond tick count */
uint32_t millis(void)
{
    return g_millis_count;
}

/* Initialize delay module — SysTick at 1ms interval */
void delay_init(void)
{
    SysTick_CLKSourceConfig(SysTick_CLKSource_HCLK);
    fac_us = SystemCoreClock / 1000000;
    fac_ms = SystemCoreClock / 1000;

    SysTick->CTRL |= SysTick_CTRL_TICKINT_Msk;
    SysTick->LOAD = fac_ms - 1;
    SysTick->CTRL |= SysTick_CTRL_ENABLE_Msk;
}

/* Delay n microseconds (blocking) */
void delay_us(u32 nus)
{
    u32 ticks;
    u32 told, tnow, tcnt = 0;
    u32 reload = SysTick->LOAD;
    ticks = nus * fac_us;
    told = SysTick->VAL;
    while(1)
    {
        tnow = SysTick->VAL;
        if(tnow != told)
        {
            if(tnow < told) tcnt += told - tnow;
            else tcnt += reload - tnow + told;
            told = tnow;
            if(tcnt >= ticks) break;
        }
    }
}

/* Delay n milliseconds (blocking) */
void delay_ms(u32 nms)
{
    u32 i;
    for(i = 0; i < nms; i++) delay_us(1000);
}

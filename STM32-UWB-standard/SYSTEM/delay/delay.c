#include "delay.h"
#include "sys.h"

#if SYSTEM_SUPPORT_OS
#include "includes.h"
#endif

static u32 fac_us = 0U;

#if SYSTEM_SUPPORT_OS

#ifdef OS_CRITICAL_METHOD
#define delay_osrunning     OSRunning
#define delay_ostickspersec OS_TICKS_PER_SEC
#define delay_osintnesting  OSIntNesting
#endif

#ifdef CPU_CFG_CRITICAL_METHOD
#define delay_osrunning     OSRunning
#define delay_ostickspersec OSCfg_TickRate_Hz
#define delay_osintnesting  OSIntNestingCtr
#endif

void delay_osschedlock(void)
{
#ifdef CPU_CFG_CRITICAL_METHOD
    OS_ERR err;
    OSSchedLock(&err);
#else
    OSSchedLock();
#endif
}

void delay_osschedunlock(void)
{
#ifdef CPU_CFG_CRITICAL_METHOD
    OS_ERR err;
    OSSchedUnlock(&err);
#else
    OSSchedUnlock();
#endif
}

void delay_ostimedly(u32 ticks)
{
#ifdef CPU_CFG_CRITICAL_METHOD
    OS_ERR err;
    OSTimeDly(ticks, OS_OPT_TIME_PERIODIC, &err);
#else
    OSTimeDly(ticks);
#endif
}

void SysTick_Handler(void)
{
    if (delay_osrunning == 1)
    {
        OSIntEnter();
        OSTimeTick();
        OSIntExit();
    }
}

void delay_init(u8 SYSCLK)
{
    u32 reload;

    SysTick_CLKSourceConfig(SysTick_CLKSource_HCLK_Div8);
    fac_us = (u32)SYSCLK / 8U;
    reload = ((u32)SYSCLK / 8U) * (1000000U / delay_ostickspersec);
    SysTick->CTRL |= SysTick_CTRL_TICKINT_Msk;
    SysTick->LOAD = reload;
    SysTick->CTRL |= SysTick_CTRL_ENABLE_Msk;
}

void delay_us(u32 nus)
{
    u32 ticks;
    u32 told;
    u32 tnow;
    u32 tcnt = 0U;
    u32 reload = SysTick->LOAD;

    ticks = nus * fac_us;
    delay_osschedlock();
    told = SysTick->VAL;
    while (1)
    {
        tnow = SysTick->VAL;
        if (tnow != told)
        {
            if (tnow < told)
            {
                tcnt += told - tnow;
            }
            else
            {
                tcnt += reload - tnow + told;
            }
            told = tnow;
            if (tcnt >= ticks)
            {
                break;
            }
        }
    }
    delay_osschedunlock();
}

void delay_ms(u16 nms)
{
    if (delay_osrunning && delay_osintnesting == 0)
    {
        u16 fac_ms = 1000U / delay_ostickspersec;
        if (nms >= fac_ms)
        {
            delay_ostimedly(nms / fac_ms);
        }
        nms %= fac_ms;
    }
    delay_us((u32)nms * 1000U);
}

#else

static void delay_dwt_enable(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0U;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

void delay_init(u8 SYSCLK)
{
    if (SystemCoreClock != 0U)
    {
        fac_us = SystemCoreClock / 1000000U;
    }
    else
    {
        fac_us = (u32)SYSCLK;
    }

    delay_dwt_enable();
}

void delay_us(u32 nus)
{
    u32 start;
    u32 ticks;

    start = DWT->CYCCNT;
    ticks = nus * fac_us;
    while ((u32)(DWT->CYCCNT - start) < ticks)
    {
        ;
    }
}

void delay_ms(u16 nms)
{
    while (nms != 0U)
    {
        delay_us(1000U);
        nms--;
    }
}

#endif

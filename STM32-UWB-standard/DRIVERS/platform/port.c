#include "port.h"
#include "deca_device_api.h"
#include "delay.h"

static volatile uint32_t signalResetDone;
static uint8_t decaIrqConfigured = 0;

/* Global tick counter - incremented in SysTick_Handler */
extern volatile uint32_t uwTick;

static void port_setup_deca_irq_line(void)
{
    EXTI_InitTypeDef EXTI_InitStructure;
    NVIC_InitTypeDef NVIC_InitStructure;

    if (decaIrqConfigured)
    {
        return;
    }

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_SYSCFG, ENABLE);
    SYSCFG_EXTILineConfig(EXTI_PortSourceGPIOB, EXTI_PinSource5);

    EXTI_ClearITPendingBit(EXTI_Line5);
    EXTI_StructInit(&EXTI_InitStructure);
    EXTI_InitStructure.EXTI_Line = EXTI_Line5;
    EXTI_InitStructure.EXTI_Mode = EXTI_Mode_Interrupt;
    EXTI_InitStructure.EXTI_Trigger = EXTI_Trigger_Rising;
    EXTI_InitStructure.EXTI_LineCmd = ENABLE;
    EXTI_Init(&EXTI_InitStructure);

    NVIC_InitStructure.NVIC_IRQChannel = DECAIRQ_EXTI_IRQn;
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 3;
    NVIC_InitStructure.NVIC_IRQChannelSubPriority = 0;
    NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
    NVIC_Init(&NVIC_InitStructure);
    NVIC_DisableIRQ(DECAIRQ_EXTI_IRQn);
    NVIC_ClearPendingIRQ(DECAIRQ_EXTI_IRQn);

    decaIrqConfigured = 1;
}

static void port_setup_dw1000_reset_irq(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;
    EXTI_InitTypeDef EXTI_InitStructure;
    NVIC_InitTypeDef NVIC_InitStructure;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_SYSCFG, ENABLE);

    GPIO_InitStructure.GPIO_Pin = DW_RESET_Pin;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IN;
    GPIO_InitStructure.GPIO_OType = GPIO_OType_OD;
    GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_NOPULL;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_2MHz;
    GPIO_Init(DW_RESET_GPIO_Port, &GPIO_InitStructure);

    SYSCFG_EXTILineConfig(EXTI_PortSourceGPIOA, EXTI_PinSource0);
    EXTI_ClearITPendingBit(EXTI_Line0);
    EXTI_StructInit(&EXTI_InitStructure);
    EXTI_InitStructure.EXTI_Line = EXTI_Line0;
    EXTI_InitStructure.EXTI_Mode = EXTI_Mode_Interrupt;
    EXTI_InitStructure.EXTI_Trigger = EXTI_Trigger_Rising;
    EXTI_InitStructure.EXTI_LineCmd = ENABLE;
    EXTI_Init(&EXTI_InitStructure);

    NVIC_InitStructure.NVIC_IRQChannel = EXTI0_IRQn;
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 3;
    NVIC_InitStructure.NVIC_IRQChannelSubPriority = 1;
    NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
    NVIC_Init(&NVIC_InitStructure);
    NVIC_ClearPendingIRQ(EXTI0_IRQn);
}

static void port_release_dw1000_reset_pin(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;
    EXTI_InitTypeDef EXTI_InitStructure;
    NVIC_InitTypeDef NVIC_InitStructure;

    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 3;
    NVIC_InitStructure.NVIC_IRQChannelSubPriority = 1;
    NVIC_InitStructure.NVIC_IRQChannel = EXTI0_IRQn;
    NVIC_InitStructure.NVIC_IRQChannelCmd = DISABLE;
    NVIC_Init(&NVIC_InitStructure);
    NVIC_ClearPendingIRQ(EXTI0_IRQn);

    EXTI_ClearITPendingBit(EXTI_Line0);
    EXTI_StructInit(&EXTI_InitStructure);
    EXTI_InitStructure.EXTI_Line = EXTI_Line0;
    EXTI_InitStructure.EXTI_Mode = EXTI_Mode_Interrupt;
    EXTI_InitStructure.EXTI_Trigger = EXTI_Trigger_Rising;
    EXTI_InitStructure.EXTI_LineCmd = DISABLE;
    EXTI_Init(&EXTI_InitStructure);

    GPIO_InitStructure.GPIO_Pin = DW_RESET_Pin;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_OUT;
    GPIO_InitStructure.GPIO_OType = GPIO_OType_OD;
    GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_NOPULL;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(DW_RESET_GPIO_Port, &GPIO_InitStructure);
    GPIO_SetBits(DW_RESET_GPIO_Port, DW_RESET_Pin);
}

unsigned long portGetTickCnt(void)
{
    return uwTick;
}

void Sleep(uint32_t x)
{
    delay_ms(x);
}

int usleep(unsigned long usec)
{
    delay_us((u32)usec);
    return 0;
}

void port_peripherals_init(void)
{
    /* All peripherals initialized in main.c */
}

ITStatus EXTI_GetITEnStatus(uint32_t x)
{
    return ((NVIC->ISER[(((uint32_t)x) >> 5UL)] &
             (uint32_t)(1UL << (((uint32_t)x) & 0x1FUL))) == (uint32_t)RESET) ? (RESET) : (SET);
}

void reset_DW1000(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;

    /* Configure RESET pin as open-drain output */
    GPIO_InitStructure.GPIO_Pin = DW_RESET_Pin;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_OUT;
    GPIO_InitStructure.GPIO_OType = GPIO_OType_OD;
    GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_NOPULL;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_2MHz;
    GPIO_Init(DW_RESET_GPIO_Port, &GPIO_InitStructure);

    /* Drive RESET low */
    GPIO_ResetBits(DW_RESET_GPIO_Port, DW_RESET_Pin);
    usleep(1);

    /* Release reset */
    setup_DW1000RSTnIRQ(0);
    Sleep(2);
}

void setup_DW1000RSTnIRQ(int enable)
{
    if (enable)
    {
        port_setup_dw1000_reset_irq();
    }
    else
    {
        port_release_dw1000_reset_pin();
    }
}

void process_dwRSTn_irq(void)
{
    signalResetDone = 1;
}

int switch_is_on(uint16_t GPIOpin)
{
    return (GPIO_ReadInputDataBit(SW_GPIO, GPIOpin)) ? (0) : (1);
}

void port_wakeup_dw1000(void)
{
    GPIO_ResetBits(DW_NSS_GPIO_Port, DW_NSS_Pin);
    Sleep(1);
    GPIO_SetBits(DW_NSS_GPIO_Port, DW_NSS_Pin);
    Sleep(7);
}

void port_wakeup_dw1000_fast(void)
{
    #define WAKEUP_TMR_MS (10)

    uint32_t x = 0;
    uint32_t timestamp = portGetTickCnt();

    setup_DW1000RSTnIRQ(0);
    signalResetDone = 0;
    setup_DW1000RSTnIRQ(1);
    port_SPIx_clear_chip_select();

    while ((signalResetDone == 0) && ((portGetTickCnt() - timestamp) < WAKEUP_TMR_MS))
    {
        x++;
    }
    setup_DW1000RSTnIRQ(0);
    port_SPIx_set_chip_select();
    usleep(35);
}

void port_set_dw1000_slowrate(void)
{
    SPI1_SetSlowRate();
}

void port_set_dw1000_fastrate(void)
{
    SPI1_SetFastRate();
}

void process_deca_irq(void)
{
    while (port_CheckEXT_IRQ() != 0)
    {
        dwt_isr();
    }
}

void port_DisableEXT_IRQ(void)
{
    port_setup_deca_irq_line();
    EXTI_ClearITPendingBit(EXTI_Line5);
    NVIC_ClearPendingIRQ(DECAIRQ_EXTI_IRQn);
    NVIC_DisableIRQ(DECAIRQ_EXTI_IRQn);
}

void port_EnableEXT_IRQ(void)
{
    port_setup_deca_irq_line();
    EXTI_ClearITPendingBit(EXTI_Line5);
    NVIC_ClearPendingIRQ(DECAIRQ_EXTI_IRQn);
    NVIC_EnableIRQ(DECAIRQ_EXTI_IRQn);
}

uint32_t port_GetEXT_IRQStatus(void)
{
    return EXTI_GetITEnStatus(DECAIRQ_EXTI_IRQn);
}

uint32_t port_CheckEXT_IRQ(void)
{
    return GPIO_ReadInputDataBit(DECAIRQ_GPIO, DW_IRQn_Pin);
}

/* EXTI0 handler for DW1000 reset pin (PA0) */
void EXTI0_IRQHandler(void)
{
    if (EXTI_GetITStatus(EXTI_Line0) != RESET)
    {
        EXTI_ClearITPendingBit(EXTI_Line0);
        process_dwRSTn_irq();
    }
}

/* EXTI9_5 handler for DW1000 IRQ pin (PB5) */
void EXTI9_5_IRQHandler(void)
{
    if (EXTI_GetITStatus(EXTI_Line5) != RESET)
    {
        EXTI_ClearITPendingBit(EXTI_Line5);
        process_deca_irq();
    }
}

/*
 * ============================================================================
 * 文件名：port.c
 * ============================================================================
 * 【文件功能】平台适配层，封装 STM32 硬件相关的操作（GPIO、中断、延时、复位）
 * 【在系统中的角色】
 *   调用者：Decawave 官方驱动 deca_device.c、application 层代码
 *   作用：将硬件操作抽象为统一接口，方便 DW1000 驱动跨平台移植
 * 【核心功能】
 *   1. DW1000 中断配置（PB5 外部中断，上升沿触发）
 *   2. DW1000 复位控制（PA0 复位引脚）
 *   3. SPI 速率切换（初始化时慢速，正常工作时快速）
 *   4. 系统时钟获取（portGetTickCnt，用于超时判断）
 *   5. 拨码开关读取（配置基站/标签角色和地址）
 * 【硬件连接】
 *   - DW1000 IRQ → PB5（EXTI5，上升沿触发 DW1000 中断）
 *   - DW1000 RST → PA0（开漏输出，低电平复位）
 *   - DW1000 CS  → PB4（SPI 片选，低电平有效）
 *   - 拨码开关   → GPIO 输入（配置角色和参数）
 * ============================================================================
 */
#include "port.h"
#include "deca_device_api.h"
#include "delay.h"

static volatile uint32_t signalResetDone;
static uint8_t decaIrqConfigured = 0;

/* Global tick counter - incremented in SysTick_Handler */
extern volatile uint32_t uwTick;

/*
 * 【函数】port_setup_deca_irq_line
 * 【功能】配置 DW1000 中断引脚（PB5）的外部中断
 * 【配置】
 *   - 引脚：PB5 → EXTI Line 5
 *   - 触发方式：上升沿（DW1000 在事件发生时拉高中断线）
 *   - 优先级：抢占优先级 3，子优先级 0
 *   - 初始状态：禁用（后续通过 port_EnableEXT_IRQ 启用）
 * 【为什么用 PB5？】DW1000 的 IRQ 引脚连接到 STM32 的 PB5，
 *   PB5 属于 EXTI9_5 中断线，所以中断处理函数是 EXTI9_5_IRQHandler
 */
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

/*
 * 【函数】port_setup_dw1000_reset_irq
 * 【功能】配置 DW1000 复位完成中断（PA0）
 * 【用途】DW1000 复位后会拉高 RST 引脚，STM32 检测到上升沿表示复位完成
 */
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

/*
 * 【函数】portGetTickCnt
 * 【功能】获取系统毫秒时钟计数（由 SysTick 中断递增）
 * 【返回】系统启动至今的毫秒数
 * 【用途】用于超时判断、性能测量、时隙调度等
 */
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

/*
 * 【函数】reset_DW1000
 * 【功能】硬件复位 DW1000 芯片
 * 【步骤】
 *   1. 将 RST 引脚配置为开漏输出
 *   2. 拉低 RST 引脚（至少 1us）
 *   3. 释放 RST 引脚，等待 DW1000 自身拉高（表示复位完成）
 *   4. 等待 2ms 让 DW1000 稳定
 */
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

/*
 * 【函数】switch_is_on
 * 【功能】读取拨码开关状态
 * 【参数】GPIOpin - 开关对应的 GPIO 引脚号
 * 【返回】1=开关打开（低电平，因为开关接地），0=开关关闭
 * 【用途】读取拨码开关配置：角色（基站/标签）、地址、通道、速率等
 */
int switch_is_on(uint16_t GPIOpin)
{
    return (GPIO_ReadInputDataBit(SW_GPIO, GPIOpin)) ? (0) : (1);
}

/*
 * 【函数】port_wakeup_dw1000
 * 【功能】通过 SPI 唤醒 DW1000（从休眠模式恢复）
 * 【原理】DW1000 休眠时 SPI 通信会唤醒它：拉低 CS → 等待 1ms → 拉高 CS → 等待 7ms
 */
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

/*
 * 【函数】process_deca_irq
 * 【功能】处理 DW1000 中断，调用 Decawave 官方的 dwt_isr() 处理中断事件
 * 【调用时机】EXTI9_5_IRQHandler 中断触发时调用
 * 【注意】用 while 循环确保处理所有待处理的中断（DW1000 可能同时产生多个中断）
 */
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

/*
 * 【中断处理函数】EXTI0_IRQHandler
 * 【触发源】DW1000 复位引脚 PA0 的上升沿
 * 【用途】DW1000 复位完成后触发此中断，设置 signalResetDone 标志
 */
void EXTI0_IRQHandler(void)
{
    if (EXTI_GetITStatus(EXTI_Line0) != RESET)
    {
        EXTI_ClearITPendingBit(EXTI_Line0);
        process_dwRSTn_irq();
    }
}

/*
 * 【中断处理函数】EXTI9_5_IRQHandler — DW1000 核心中断入口
 * 【触发源】DW1000 IRQ 引脚 PB5 的上升沿
 * 【功能】DW1000 在以下事件发生时触发中断：
 *   - 帧发送完成（TX_DONE）
 *   - 帧接收成功（RX_OKAY）
 *   - 帧接收超时（RX_TIMEOUT）
 *   - 帧接收错误（RX_ERROR）
 * 【处理】调用 process_deca_irq() → dwt_isr()，由 Decawave 官方驱动解析中断类型
 *         并调用预先注册的回调函数（rx_ok_cb_tag/rx_to_cb_tag 等）
 */
void EXTI9_5_IRQHandler(void)
{
    if (EXTI_GetITStatus(EXTI_Line5) != RESET)
    {
        EXTI_ClearITPendingBit(EXTI_Line5);
        process_deca_irq();
    }
}

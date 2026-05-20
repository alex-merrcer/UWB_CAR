/*
 * ============================================================================
 * 文件名：usart2.c
 * ============================================================================
 * 【文件功能】多串口初始化与基础收发实现
 * 【在系统中的角色】
 *   串口是控制器与外界通信的基础通道。
 *   调用链：
 *   - USART2 RX 中断 → telemetry_rx_byte() → 遥测命令解析
 *   - UART4 RX 中断 → wireless_rx_byte() → 无线导航命令解析
 *   - USART2 TX → usart2_write_bytes() → 状态回传
 * 【串口分工】
 *   USART2（PA2/PA3）：调试遥测与标定命令（115200bps）
 *   USART3（PB10/PB11）：TMC2209 驱动配置（115200bps）
 *   UART4（PC10/PC11）：无线导航命令（115200bps）
 *   UART5（PC12/PD2）：预留扩展口
 * 【中断优先级】
 *   CAN1 RX0 = 0（最高）> UART4 = 2 > USART2 = 3
 * ============================================================================
 */
#include "usart2.h"
#include "telemetry.h"
#include "wireless.h"

/*
 * 【函数】usart_common_init
 * 【功能】通用串口初始化过程（内部函数）
 * 【参数】
 *   usart         — 目标串口外设（USART2/USART3/UART4/UART5）
 *   baudrate      — 波特率（如 115200）
 *   enable_rx_irq — 是否打开接收中断（ENABLE/DISABLE）
 * 【配置】8N1（8 位数据、无校验、1 位停止位），无硬件流控
 */
static void usart_common_init(USART_TypeDef *usart, uint32_t baudrate, FunctionalState enable_rx_irq)
{
    USART_InitTypeDef usart_init_structure;

    USART_StructInit(&usart_init_structure);
    usart_init_structure.USART_BaudRate = baudrate;
    usart_init_structure.USART_WordLength = USART_WordLength_8b;
    usart_init_structure.USART_StopBits = USART_StopBits_1;
    usart_init_structure.USART_Parity = USART_Parity_No;
    usart_init_structure.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    usart_init_structure.USART_Mode = USART_Mode_Rx | USART_Mode_Tx;
    USART_Init(usart, &usart_init_structure);
    USART_Cmd(usart, ENABLE);

    if (enable_rx_irq == ENABLE)
    {
        USART_ITConfig(usart, USART_IT_RXNE, ENABLE);
    }
}

void usart2_init(u32 bound)
{
    GPIO_InitTypeDef gpio_init_structure;
    NVIC_InitTypeDef nvic_init_structure;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_USART2, ENABLE);

    /* PA2 -> USART2_TX。 */
    gpio_init_structure.GPIO_Pin = GPIO_Pin_2;
    gpio_init_structure.GPIO_Speed = GPIO_Speed_50MHz;
    gpio_init_structure.GPIO_Mode = GPIO_Mode_AF_PP;
    GPIO_Init(GPIOA, &gpio_init_structure);

    /* PA3 -> USART2_RX。 */
    gpio_init_structure.GPIO_Pin = GPIO_Pin_3;
    gpio_init_structure.GPIO_Mode = GPIO_Mode_IN_FLOATING;
    GPIO_Init(GPIOA, &gpio_init_structure);

    /* USART2 接收中断用于解析遥测/标定命令。 */
    nvic_init_structure.NVIC_IRQChannel = USART2_IRQn;
    nvic_init_structure.NVIC_IRQChannelPreemptionPriority = 3U;
    nvic_init_structure.NVIC_IRQChannelSubPriority = 1U;
    nvic_init_structure.NVIC_IRQChannelCmd = ENABLE;
    NVIC_Init(&nvic_init_structure);

    usart_common_init(USART2, bound, ENABLE);
}

void usart3_init(u32 bound)
{
    GPIO_InitTypeDef gpio_init_structure;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_USART3, ENABLE);

    gpio_init_structure.GPIO_Pin = GPIO_Pin_10;
    gpio_init_structure.GPIO_Speed = GPIO_Speed_50MHz;
    gpio_init_structure.GPIO_Mode = GPIO_Mode_AF_PP;
    GPIO_Init(GPIOB, &gpio_init_structure);

    gpio_init_structure.GPIO_Pin = GPIO_Pin_11;
    gpio_init_structure.GPIO_Mode = GPIO_Mode_IN_FLOATING;
    GPIO_Init(GPIOB, &gpio_init_structure);

    usart_common_init(USART3, bound, DISABLE);
}

void uart4_init(u32 bound)
{
    GPIO_InitTypeDef gpio_init_structure;
    NVIC_InitTypeDef nvic_init_structure;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOC, ENABLE);
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_UART4, ENABLE);

    /* PC10 -> UART4_TX。 */
    gpio_init_structure.GPIO_Pin = GPIO_Pin_10;
    gpio_init_structure.GPIO_Speed = GPIO_Speed_50MHz;
    gpio_init_structure.GPIO_Mode = GPIO_Mode_AF_PP;
    GPIO_Init(GPIOC, &gpio_init_structure);

    /* PC11 -> UART4_RX。 */
    gpio_init_structure.GPIO_Pin = GPIO_Pin_11;
    gpio_init_structure.GPIO_Mode = GPIO_Mode_IN_FLOATING;
    GPIO_Init(GPIOC, &gpio_init_structure);

    /* UART4 接收中断用于解析无线目标点命令。 */
    nvic_init_structure.NVIC_IRQChannel = UART4_IRQn;
    nvic_init_structure.NVIC_IRQChannelPreemptionPriority = 2U;
    nvic_init_structure.NVIC_IRQChannelSubPriority = 1U;
    nvic_init_structure.NVIC_IRQChannelCmd = ENABLE;
    NVIC_Init(&nvic_init_structure);

    usart_common_init(UART4, bound, ENABLE);
}

void uart5_init(u32 bound)
{
    GPIO_InitTypeDef gpio_init_structure;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOC | RCC_APB2Periph_GPIOD, ENABLE);
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_UART5, ENABLE);

    gpio_init_structure.GPIO_Pin = GPIO_Pin_12;
    gpio_init_structure.GPIO_Speed = GPIO_Speed_50MHz;
    gpio_init_structure.GPIO_Mode = GPIO_Mode_AF_PP;
    GPIO_Init(GPIOC, &gpio_init_structure);

    gpio_init_structure.GPIO_Pin = GPIO_Pin_2;
    gpio_init_structure.GPIO_Mode = GPIO_Mode_IN_FLOATING;
    GPIO_Init(GPIOD, &gpio_init_structure);

    usart_common_init(UART5, bound, DISABLE);
}

void usart2_write_byte(uint8_t data)
{
    USART_SendData(USART2, data);
    while (USART_GetFlagStatus(USART2, USART_FLAG_TC) == RESET)
    {
    }
}

void usart2_write_bytes(const uint8_t *data, uint16_t len)
{
    uint16_t index;

    if (data == 0)
    {
        return;
    }

    for (index = 0U; index < len; ++index)
    {
        usart2_write_byte(data[index]);
    }
}

void usart2_write_string(const char *text)
{
    if (text == 0)
    {
        return;
    }

    while (*text != '\0')
    {
        usart2_write_byte((uint8_t)(*text));
        text++;
    }
}

void USART2_IRQHandler(void)
{
    if (USART_GetITStatus(USART2, USART_IT_RXNE) != RESET)
    {
        uint8_t data = (uint8_t)USART_ReceiveData(USART2);

        /* 遥测命令全部交给 telemetry 模块解析。 */
        telemetry_rx_byte(data);
        USART_ClearITPendingBit(USART2, USART_IT_RXNE);
    }
}

void UART4_IRQHandler(void)
{
    if (USART_GetITStatus(UART4, USART_IT_RXNE) != RESET)
    {
        uint8_t data = (uint8_t)USART_ReceiveData(UART4);

        /* 无线导航命令由 wireless 模块解析。 */
        wireless_rx_byte(data);
        USART_ClearITPendingBit(UART4, USART_IT_RXNE);
    }
}

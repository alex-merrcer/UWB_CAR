#include "board.h"

/**
 * @file board.c
 * @brief 板级初始化实现。
 *
 * 该文件把控制端启动时真正依赖的底层初始化集中在一起，
 * 让 `main.c` 只关注系统级流程，而不直接操作外设细节。
 */

void nvic_init(void)
{
    NVIC_InitTypeDef nvic_init_structure;

    /* 整个工程统一采用 4 位抢占优先级分组。 */
    NVIC_PriorityGroupConfig(NVIC_PriorityGroup_4);

    /* 使能 CAN1 RX0 中断，用于接收定位数据帧。 */
    nvic_init_structure.NVIC_IRQChannel = USB_LP_CAN1_RX0_IRQn;
    nvic_init_structure.NVIC_IRQChannelPreemptionPriority = 0;
    nvic_init_structure.NVIC_IRQChannelSubPriority = 0;
    nvic_init_structure.NVIC_IRQChannelCmd = ENABLE;
    NVIC_Init(&nvic_init_structure);
}

void clock_init(void)
{
    /* 打开 GPIOA/GPIOB/AFIO 时钟，为 CAN 管脚复用做准备。 */
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_GPIOB | RCC_APB2Periph_AFIO, ENABLE);

    /* 打开 CAN1 外设时钟。 */
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_CAN1, ENABLE);

    /* 关闭 JTAG，仅保留 SWD，释放部分管脚资源。 */
    GPIO_PinRemapConfig(GPIO_Remap_SWJ_JTAGDisable, ENABLE);
}

void can_init(void)
{
    GPIO_InitTypeDef gpio_init_structure;
    CAN_InitTypeDef can_init_structure;
    CAN_FilterInitTypeDef can_filter_init_structure;
    __IO uint16_t id_l;
    __IO uint16_t id_h;
    __IO uint16_t mask_l;
    __IO uint16_t mask_h;

    /* PB9 配置为 CAN_TX。 */
    gpio_init_structure.GPIO_Pin = GPIO_Pin_9;
    gpio_init_structure.GPIO_Speed = GPIO_Speed_50MHz;
    gpio_init_structure.GPIO_Mode = GPIO_Mode_AF_PP;
    GPIO_Init(GPIOB, &gpio_init_structure);

    /* PB8 配置为 CAN_RX。 */
    gpio_init_structure.GPIO_Pin = GPIO_Pin_8;
    gpio_init_structure.GPIO_Mode = GPIO_Mode_IPU;
    GPIO_Init(GPIOB, &gpio_init_structure);

    /* 将 CAN1 重映射到 PB8/PB9。 */
    GPIO_PinRemapConfig(GPIO_Remap1_CAN1, ENABLE);

    /* 配置 CAN1 为 500 kbps 标准工作模式。 */
    CAN_StructInit(&can_init_structure);
    can_init_structure.CAN_TTCM = DISABLE;
    can_init_structure.CAN_ABOM = DISABLE;
    can_init_structure.CAN_AWUM = DISABLE;
    can_init_structure.CAN_NART = DISABLE;
    can_init_structure.CAN_RFLM = DISABLE;
    can_init_structure.CAN_TXFP = DISABLE;
    can_init_structure.CAN_Mode = CAN_Mode_Normal;
    can_init_structure.CAN_SJW = CAN_SJW_1tq;
    can_init_structure.CAN_BS1 = CAN_BS1_9tq;
    can_init_structure.CAN_BS2 = CAN_BS2_2tq;
    can_init_structure.CAN_Prescaler = 6;
    CAN_Init(CAN1, &can_init_structure);

    /* 当前直接放通所有标准帧，由协议层根据 ID 自行筛选。 */
    id_h = 0x0000;
    id_l = CAN_Id_Standard;
    mask_h = 0x0000;
    mask_l = 0x0000;

    can_filter_init_structure.CAN_FilterNumber = 1;
    can_filter_init_structure.CAN_FilterMode = CAN_FilterMode_IdMask;
    can_filter_init_structure.CAN_FilterScale = CAN_FilterScale_32bit;
    can_filter_init_structure.CAN_FilterIdHigh = id_h;
    can_filter_init_structure.CAN_FilterIdLow = id_l;
    can_filter_init_structure.CAN_FilterMaskIdHigh = mask_h;
    can_filter_init_structure.CAN_FilterMaskIdLow = mask_l;
    can_filter_init_structure.CAN_FilterFIFOAssignment = CAN_FIFO0;
    can_filter_init_structure.CAN_FilterActivation = ENABLE;
    CAN_FilterInit(&can_filter_init_structure);

    /* 使能 FIFO0 接收中断。 */
    CAN_ITConfig(CAN1, CAN_IT_FMP0, ENABLE);
}

void board_init(void)
{
    /* 按固定顺序完成板级初始化。 */
    nvic_init();
    clock_init();
    can_init();
}

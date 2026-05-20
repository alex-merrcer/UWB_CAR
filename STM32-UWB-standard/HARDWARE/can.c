/*
 * ============================================================================
 * 文件名：can.c
 * ============================================================================
 * 【文件功能】CAN1 总线初始化、发送和接收功能，用于 UWB 标签与主控之间的数据通信
 * 【在系统中的角色】
 *   本文件是 CAN 通信的硬件驱动层。
 *   调用链：dw_main.c (CAN1_SendData) → 本文件 → CAN1 硬件
 *   CAN1 挂在 APB1 总线上（42MHz），配置为 500Kbps 通信速率。
 * 【数据流】
 *   发送方向：标签端 dw_main.c → CAN1_SendData() → CAN 总线 → 主控板
 *     - 帧 ID 0x100：4 个基站距离（各 2 字节 int16，单位 mm）
 *     - 帧 ID 0x101：标签坐标 + 解算状态
 *   接收方向：主控板 → CAN 总线 → CAN1_RX0_IRQHandler() → CAN1_RxCallback()
 * 【核心函数】
 *   1. CAN1_Init()       — 初始化 CAN1（500Kbps，全接收过滤器，RX 中断）
 *   2. CAN1_SendData()   — 发送一帧 CAN 数据（标准帧，最长 8 字节，带超时）
 *   3. CAN1_RxCallback() — 接收回调函数（weak，用户可覆盖）
 * 【CAN 波特率计算】
 *   APB1 = 42MHz，位时间 = (1 + BS1 + BS2) × Prescaler / APB1
 *        = (1 + 6 + 7) × 6 / 42MHz = 14 × 6 / 42MHz = 2μs → 500Kbps
 * ============================================================================
 */
#include "can.h"
#include <string.h>

/*
 * 【函数】CAN1_Init
 * 【功能】初始化 CAN1 外设，配置波特率、过滤器和接收中断
 * 【配置详情】
 *   - 波特率：500Kbps（APB1=42MHz, BS1=6tq, BS2=7tq, Prescaler=6）
 *   - 模式：正常模式（非回环测试）
 *   - 过滤器：全部接收（掩码=0x0000），方便调试
 *   - 接收中断：FIFO0 有新消息时触发 CAN1_RX0_IRQn
 *   - 中断优先级：抢占优先级 2，子优先级 0
 * 【注意】CAN_ABOM=DISABLE 表示不启用自动总线关闭管理，
 *          如果总线出现严重错误，需要软件手动恢复
 */
void CAN1_Init(void)
{
    CAN_InitTypeDef CAN_InitStructure;
    CAN_FilterInitTypeDef CAN_FilterInitStructure;
    NVIC_InitTypeDef NVIC_InitStructure;

    RCC_APB1PeriphClockCmd(RCC_APB1Periph_CAN1, ENABLE);

    CAN_DeInit(CAN1);
    CAN_StructInit(&CAN_InitStructure);

    /* CAN1 configuration: 500Kbps @ 42MHz APB1 */
    CAN_InitStructure.CAN_TTCM = DISABLE;
    CAN_InitStructure.CAN_ABOM = DISABLE;
    CAN_InitStructure.CAN_AWUM = DISABLE;
    CAN_InitStructure.CAN_NART = DISABLE;
    CAN_InitStructure.CAN_RFLM = DISABLE;
    CAN_InitStructure.CAN_TXFP = DISABLE;
    CAN_InitStructure.CAN_Mode = CAN_Mode_Normal;
    CAN_InitStructure.CAN_SJW = CAN_SJW_1tq;
    CAN_InitStructure.CAN_BS1 = CAN_BS1_6tq;
    CAN_InitStructure.CAN_BS2 = CAN_BS2_7tq;
    CAN_InitStructure.CAN_Prescaler = 6; /* 42MHz / (1+6+7) / 6 = 500Kbps */
    CAN_Init(CAN1, &CAN_InitStructure);

    /* Filter: accept all */
    CAN_FilterInitStructure.CAN_FilterNumber = 0;
    CAN_FilterInitStructure.CAN_FilterMode = CAN_FilterMode_IdMask;
    CAN_FilterInitStructure.CAN_FilterScale = CAN_FilterScale_32bit;
    CAN_FilterInitStructure.CAN_FilterIdHigh = 0x0000;
    CAN_FilterInitStructure.CAN_FilterIdLow = 0x0000;
    CAN_FilterInitStructure.CAN_FilterMaskIdHigh = 0x0000;
    CAN_FilterInitStructure.CAN_FilterMaskIdLow = 0x0000;
    CAN_FilterInitStructure.CAN_FilterFIFOAssignment = CAN_Filter_FIFO0;
    CAN_FilterInitStructure.CAN_FilterActivation = ENABLE;
    CAN_FilterInit(&CAN_FilterInitStructure);

    /* Enable CAN1 RX0 interrupt */
    CAN_ITConfig(CAN1, CAN_IT_FMP0, ENABLE);
    NVIC_InitStructure.NVIC_IRQChannel = CAN1_RX0_IRQn;
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 2;
    NVIC_InitStructure.NVIC_IRQChannelSubPriority = 0;
    NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
    NVIC_Init(&NVIC_InitStructure);
}

/*
 * 【函数】CAN1_SendData
 * 【功能】发送一帧标准 CAN 数据帧
 * 【参数】
 *   id   — 标准帧 ID（11 位），如 0x100=距离数据, 0x101=坐标数据
 *   data — 指向待发送数据的指针
 *   len  — 数据长度（0~8，超过 8 自动截断为 8）
 * 【返回】1=发送成功, 0=发送失败（无空闲邮箱或超时）
 * 【实现】
 *   1. 填充 TxMessage 结构体（标准帧、数据帧、DLC、数据）
 *   2. CAN_Transmit() 申请一个空闲发送邮箱
 *   3. 轮询等待发送完成（带超时防止死循环）
 */
uint8_t CAN1_SendData(uint32_t id, uint8_t *data, uint8_t len)
{
    CanTxMsg TxMessage;
    uint8_t mailbox;
    uint32_t timeout = 0x0000FFFF;

    TxMessage.StdId = id;                       /* 标准帧 ID */
    TxMessage.IDE = CAN_Id_Standard;            /* 标准帧（11 位 ID） */
    TxMessage.RTR = CAN_RTR_Data;               /* 数据帧（非远程帧） */
    TxMessage.DLC = (len > 8) ? 8 : len;        /* 数据长度，最大 8 字节 */
    memcpy(TxMessage.Data, data, TxMessage.DLC); /* 拷贝数据到发送缓冲区 */

    mailbox = CAN_Transmit(CAN1, &TxMessage);   /* 申请空闲邮箱并启动发送 */
    if (mailbox == CAN_TxStatus_NoMailBox)       /* 3 个邮箱都忙，发送失败 */
        return 0;

    /* 等待发送完成，带超时保护（防止总线错误时死循环） */
    while ((CAN_TransmitStatus(CAN1, mailbox) != CAN_TxStatus_Ok) && (timeout--));
    return (timeout != 0) ? 1 : 0;              /* timeout!=0 表示发送成功 */
}

/*
 * 【函数】CAN1_RxCallback
 * 【功能】CAN 接收回调函数（weak 默认实现，用户可在其他文件中覆盖）
 * 【参数】msg — 指向接收到的 CAN 消息结构体
 * 【说明】在 dw_main.c 或 uwb_can.c 中覆盖此函数来处理接收到的 CAN 数据
 *         weak 关键字允许用户在不修改本文件的情况下提供自己的实现
 */
__weak void CAN1_RxCallback(CanRxMsg *msg)
{
    (void)msg;                                  /* 默认空实现，防止编译警告 */
}

/*
 * 【函数】CAN1_RX0_IRQHandler
 * 【功能】CAN1 FIFO0 接收中断服务函数
 * 【触发条件】FIFO0 中收到新消息（FMP0 标志位非零）
 * 【处理流程】
 *   1. 检查 FIFO0 是否有新消息
 *   2. 从 FIFO0 读取消息到 RxMessage
 *   3. 调用 CAN1_RxCallback() 通知上层处理
 *   4. 清除中断标志位
 * 【注意】CAN1 的 FIFO0 和 FIFO1 各有独立的中断向量，
 *          本项目只使用 FIFO0（过滤器配置为 FIFO0）
 */
void CAN1_RX0_IRQHandler(void)
{
    CanRxMsg RxMessage;
    if (CAN_GetITStatus(CAN1, CAN_IT_FMP0) != RESET)  /* FIFO0 有新消息 */
    {
        CAN_Receive(CAN1, CAN_FIFO0, &RxMessage);     /* 读取消息 */
        CAN1_RxCallback(&RxMessage);                   /* 调用回调处理 */
        CAN_ClearITPendingBit(CAN1, CAN_IT_FMP0);     /* 清除中断标志 */
    }
}

/*
 * ============================================================================
 * 文件名：spi.c
 * ============================================================================
 * 【文件功能】SPI1 外设初始化及读写函数，用于 STM32 与 DW1000 芯片之间的通信
 * 【在系统中的角色】
 *   本文件是 DW1000 驱动的最底层通信接口。
 *   调用链：deca_spi.c (readfromspi/writetospi) → 本文件 → SPI1 硬件
 *   SPI1 挂在 APB2 总线上（84MHz），通过分频器控制时钟速率：
 *     - 慢速模式：84MHz / 32 = 2.625MHz（DW1000 初始化阶段必须用慢速）
 *     - 快速模式：84MHz / 4 = 21MHz（配置完成后切快速以提高通信效率）
 * 【核心函数】
 *   1. SPI1_Init()           — 初始化 SPI1（Mode 0, MSB first, 8-bit）
 *   2. SPI1_SetSlowRate()    — 切换到慢速模式（2.625MHz）
 *   3. SPI1_SetFastRate()    — 切换到快速模式（21MHz）
 *   4. SPI1_ReadWriteByte()  — 全双工读写一个字节（发送同时接收）
 * 【SPI 模式说明】
 *   DW1000 使用 SPI Mode 0：CPOL=0（空闲时 SCK 低电平），CPHA=0（第一个边沿采样）
 * ============================================================================
 */
#include "spi.h"

/*
 * 【函数】SPI1_Init
 * 【功能】初始化 SPI1 外设
 * 【配置】
 *   - 全双工模式（2 线，MOSI + MISO）
 *   - 主机模式
 *   - 8 位数据宽度
 *   - SPI Mode 0（CPOL=0, CPHA=0）
 *   - 软件控制 NSS（通过 GPIO 手动拉低/拉高片选）
 *   - MSB 先发送
 *   - 初始分频 32（慢速模式，2.625MHz）
 */
void SPI1_Init(void)
{
    SPI_InitTypeDef SPI_InitStructure;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_SPI1, ENABLE);

    SPI_InitStructure.SPI_Direction = SPI_Direction_2Lines_FullDuplex;
    SPI_InitStructure.SPI_Mode = SPI_Mode_Master;
    SPI_InitStructure.SPI_DataSize = SPI_DataSize_8b;
    SPI_InitStructure.SPI_CPOL = SPI_CPOL_Low;
    SPI_InitStructure.SPI_CPHA = SPI_CPHA_1Edge;
    SPI_InitStructure.SPI_NSS = SPI_NSS_Soft;
    SPI_InitStructure.SPI_BaudRatePrescaler = SPI_BaudRatePrescaler_32; /* slow rate init */
    SPI_InitStructure.SPI_FirstBit = SPI_FirstBit_MSB;
    SPI_InitStructure.SPI_CRCPolynomial = 10;
    SPI_Init(SPI1, &SPI_InitStructure);

    SPI_Cmd(SPI1, ENABLE);
}

/*
 * 【函数】SPI1_SetSlowRate
 * 【功能】将 SPI1 时钟切换到慢速模式（84MHz / 32 = 2.625MHz）
 * 【使用场景】DW1000 初始化阶段，芯片 PLL 未锁定时必须使用慢速 SPI
 * 【实现】修改 CR1 寄存器的 BR[2:0] 位（波特率分频器）
 * 【注意】修改 BR 位前必须先关闭 SPI，修改后再重新使能
 */
void SPI1_SetSlowRate(void)
{
    SPI_Cmd(SPI1, DISABLE);
    SPI1->CR1 &= ~SPI_CR1_BR;                      /* 清除 BR[2:0] 位 */
    SPI1->CR1 |= SPI_BaudRatePrescaler_32;          /* 84MHz/32 = 2.625MHz */
    SPI_Cmd(SPI1, ENABLE);
}

/*
 * 【函数】SPI1_SetFastRate
 * 【功能】将 SPI1 时钟切换到快速模式（84MHz / 4 = 21MHz）
 * 【使用场景】DW1000 配置完成后，切换到快速 SPI 以提高通信效率
 * 【实现】修改 CR1 寄存器的 BR[2:0] 位
 */
void SPI1_SetFastRate(void)
{
    SPI_Cmd(SPI1, DISABLE);
    SPI1->CR1 &= ~SPI_CR1_BR;                      /* 清除 BR[2:0] 位 */
    SPI1->CR1 |= SPI_BaudRatePrescaler_4;           /* 84MHz/4 = 21MHz */
    SPI_Cmd(SPI1, ENABLE);
}

/*
 * 【函数】SPI1_ReadWriteByte
 * 【功能】全双工读写一个字节（SPI 是全双工协议，发送一个字节的同时会接收一个字节）
 * 【参数】txdata — 要发送的字节
 * 【返回】接收到的字节
 * 【实现原理】
 *   1. 等待 TXE（发送缓冲区空）标志位 → 说明上一次发送已完成
 *   2. 写入 DR 寄存器（启动发送，同时硬件自动接收）
 *   3. 等待 RXNE（接收缓冲区非空）标志位 → 说明数据已收到
 *   4. 读取 DR 寄存器（获取接收到的数据）
 */
uint8_t SPI1_ReadWriteByte(uint8_t txdata)
{
    while (SPI_I2S_GetFlagStatus(SPI1, SPI_I2S_FLAG_TXE) == RESET);  /* 等待发送缓冲区空 */
    SPI_I2S_SendData(SPI1, txdata);                                    /* 写数据启动传输 */
    while (SPI_I2S_GetFlagStatus(SPI1, SPI_I2S_FLAG_RXNE) == RESET);  /* 等待接收完成 */
    return SPI_I2S_ReceiveData(SPI1);                                   /* 返回接收到的数据 */
}

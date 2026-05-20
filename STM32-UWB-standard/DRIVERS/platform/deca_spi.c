/*
 * ============================================================================
 * 文件名：deca_spi.c
 * ============================================================================
 * 【文件功能】实现 STM32 与 DW1000 芯片之间的 SPI 通信读写操作
 * 【在系统中的角色】
 *   调用者：Decawave 官方驱动 deca_device.c 通过函数指针调用本文件的函数
 *   作用：DW1000 的所有寄存器读写、数据收发都通过 SPI 总线完成
 *   硬件：使用 STM32 的 SPI1，CS 引脚由 GPIO 控制
 * 【核心函数】
 *   - writetospi(): 向 DW1000 写入数据（寄存器配置、发送数据）
 *   - readfromspi(): 从 DW1000 读取数据（寄存器状态、接收数据）
 * 【SPI 协议要点】
 *   DW1000 的 SPI 帧格式：
 *   - 写操作：[CS低] → [头部: 寄存器地址+子地址] → [数据体] → [CS高]
 *   - 读操作：[CS低] → [头部: 寄存器地址+子地址+0x00填充] → [CS高] → 读取数据
 *   注意：SPI 是全双工的，发送的同时也在接收，但写操作时忽略接收数据
 * ============================================================================
 */
#include "deca_spi.h"
#include "deca_device_api.h"
#include "port.h"
#include "spi.h"
#include "gpio.h"

/*
 * 【函数】openspi / closespi
 * 【功能】SPI 设备的打开和关闭（本项目中为空实现，因为 SPI 始终保持开启）
 * 【说明】在某些平台（如 Linux）需要打开/关闭设备文件，STM32 中不需要
 */
int openspi(void)
{
    return 0;
}

int closespi(void)
{
    return 0;
}

/*
 * 【函数】writetospi
 * 【功能】通过 SPI 向 DW1000 写入数据
 * 【参数】
 *   headerLength - 头部长度（1~3 字节，包含寄存器地址和子地址）
 *   headerBuffer - 头部数据指针
 *   bodyLength   - 数据体长度
 *   bodyBuffer   - 数据体数据指针
 * 【返回】0 成功
 * 【SPI 写操作流程】
 *   1. 等待 SPI 空闲（BSY 标志清零）
 *   2. 拉低 CS（选中 DW1000）
 *   3. 发送头部字节（寄存器地址）
 *   4. 发送数据体字节
 *   5. 拉高 CS（释放 DW1000）
 * 【注意】SPI 是全双工的，发送时会收到数据，但写操作中忽略接收数据
 */
int writetospi(uint16_t headerLength,
               const uint8_t *headerBuffer,
               uint32_t bodyLength,
               const uint8_t *bodyBuffer)
{
    /* 等待 SPI 总线空闲，防止上一次传输未完成 */
    while (SPI_I2S_GetFlagStatus(SPI1, SPI_I2S_FLAG_BSY) != RESET);

    /* 拉低 CS，选中 DW1000（CS 低电平有效） */
    GPIO_ResetBits(DW_NSS_GPIO_Port, DW_NSS_Pin);

    /* 发送头部字节（寄存器地址 + 子地址） */
    while (headerLength--)
    {
        while (SPI_I2S_GetFlagStatus(SPI1, SPI_I2S_FLAG_TXE) == RESET);  /* 等待发送缓冲区空 */
        SPI_I2S_SendData(SPI1, *headerBuffer++);                          /* 发送一个字节 */
        while (SPI_I2S_GetFlagStatus(SPI1, SPI_I2S_FLAG_RXNE) == RESET); /* 等待接收完成 */
        (void)SPI_I2S_ReceiveData(SPI1);                                  /* 读取并丢弃（清除 RXNE 标志） */
    }

    /* 发送数据体 */
    while (bodyLength--)
    {
        while (SPI_I2S_GetFlagStatus(SPI1, SPI_I2S_FLAG_TXE) == RESET);
        SPI_I2S_SendData(SPI1, *bodyBuffer++);
        while (SPI_I2S_GetFlagStatus(SPI1, SPI_I2S_FLAG_RXNE) == RESET);
        (void)SPI_I2S_ReceiveData(SPI1);
    }

    /* 拉高 CS，释放 DW1000，本次写操作完成 */
    GPIO_SetBits(DW_NSS_GPIO_Port, DW_NSS_Pin);

    return 0;
}

/*
 * 【函数】readfromspi
 * 【功能】通过 SPI 从 DW1000 读取数据
 * 【参数】
 *   headerLength - 头部长度（1~3 字节，包含寄存器地址和子地址）
 *   headerBuffer - 头部数据指针
 *   readlength   - 要读取的数据长度
 *   readBuffer   - [输出] 读取到的数据缓冲区
 * 【返回】0 成功
 * 【SPI 读操作流程】
 *   1. 等待 SPI 空闲
 *   2. 拉低 CS
 *   3. 发送头部字节（告诉 DW1000 要读哪个寄存器）
 *   4. 继续发送 0x00 填充字节（在发送的同时接收数据）
 *   5. 拉高 CS
 *   6. 从接收缓冲区中提取有效数据（跳过头部对应的字节）
 * 【为什么要发送 0x00 填充？】
 *   SPI 是全双工的，要读数据就必须发送东西。发送 0x00 是"空操作"，
 *   DW1000 收到 0x00 不会做任何处理，但我们能同时收到 DW1000 返回的数据。
 */
int readfromspi(uint16_t headerLength,
                const uint8_t *headerBuffer,
                uint32_t readlength,
                uint8_t *readBuffer)
{
    uint8_t spi_TmpBuffer[BUFFLEN];  /* 临时缓冲区，存放所有收发的字节 */
    uint16_t total = headerLength + readlength;
    uint16_t i;

    assert_param(total < BUFFLEN);  /* 防止缓冲区溢出 */

    /* 等待 SPI 总线空闲 */
    while (SPI_I2S_GetFlagStatus(SPI1, SPI_I2S_FLAG_BSY) != RESET);

    /* 拉低 CS，选中 DW1000 */
    GPIO_ResetBits(DW_NSS_GPIO_Port, DW_NSS_Pin);

    /*
     * 发送头部 + 接收所有字节
     * 前 headerLength 个字节：发送头部（寄存器地址），接收的是无用数据
     * 后 readlength 个字节：发送 0x00（填充），接收的是有效数据
     */
    for (i = 0; i < total; i++)
    {
        while (SPI_I2S_GetFlagStatus(SPI1, SPI_I2S_FLAG_TXE) == RESET);
        SPI_I2S_SendData(SPI1, (i < headerLength) ? headerBuffer[i] : 0x00);
        while (SPI_I2S_GetFlagStatus(SPI1, SPI_I2S_FLAG_RXNE) == RESET);
        spi_TmpBuffer[i] = SPI_I2S_ReceiveData(SPI1);
    }

    /* 拉高 CS，释放 DW1000 */
    GPIO_SetBits(DW_NSS_GPIO_Port, DW_NSS_Pin);

    /* 从临时缓冲区中提取有效数据（跳过头部对应的字节） */
    memcpy(readBuffer, &spi_TmpBuffer[headerLength], readlength);

    return 0;
}

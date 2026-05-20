/*
 * ============================================================================
 * 文件名：tmc2209.c
 * ============================================================================
 * 【文件功能】TMC2209 步进驱动器 UART 配置实现
 * 【在系统中的角色】
 *   在 stepper_init() 中被调用，通过 USART3 向两颗 TMC2209 写入寄存器，
 *   配置电流、细分、斩波模式等参数。初始化完成后关闭 USART3。
 * 【通信协议】
 *   TMC2209 UART 写帧格式（8 字节）：
 *   [0x05] [从机地址] [寄存器|0x80] [数据3] [数据2] [数据1] [数据0] [CRC]
 *   CRC = XOR(前 7 字节)
 * 【关键寄存器】
 *   0x10 — IHOLD_IRUN：保持电流 + 运行电流 + 电流衰减延时
 *   0x6C — CHOPCONF：细分、斩波模式、MRES 等
 *   0x13 — TPWMTHRS：静音模式切换门限
 * ============================================================================
 */
#include "tmc2209.h"
#include "usart2.h"
#include "delay.h"

/*
 * 【函数】tmc2209_calc_crc
 * 【功能】计算 TMC2209 UART 帧的简单校验值
 * 【算法】逐字节异或（XOR），取低 8 位
 * 【参数】data — 帧数据指针，len — 参与校验的字节数
 * 【返回】CRC 校验值
 */
static uint8_t tmc2209_calc_crc(uint8_t *data, uint8_t len)
{
    uint8_t crc = 0;
    uint8_t index;

    for (index = 0; index < len; index++)
    {
        /* 逐字节异或，相当于奇偶校验的扩展形式 */
        crc ^= data[index];
    }

    return (uint8_t)(crc & 0xFF);
}

/*
 * 【函数】tmc2209_write_reg
 * 【功能】向指定从机地址的 TMC2209 寄存器写入 32 位数据
 * 【参数】
 *   slave_addr — 驱动器地址（0 或 1，由 MS1/MS2 引脚决定）
 *   reg        — 寄存器地址
 *   data       — 32 位寄存器值
 * 【协议帧结构】
 *   buf[0] = 0x05        — 同步字节（TMC2209 固定）
 *   buf[1] = slave_addr   — 从机地址
 *   buf[2] = reg | 0x80   — 寄存器地址 + 写标志位
 *   buf[3..6] = data      — 32 位数据，大端序
 *   buf[7] = CRC          — 校验值
 */
static void tmc2209_write_reg(uint8_t slave_addr, uint8_t reg, uint32_t data)
{
    uint8_t buf[8];
    uint8_t index;

    /* 按 TMC2209 UART 写寄存器协议组包 */
    buf[0] = 0x05;                              /* 同步字节 */
    buf[1] = slave_addr;                        /* 从机地址 */
    buf[2] = reg | 0x80;                        /* 寄存器地址 + 写标志(bit7=1) */
    buf[3] = (uint8_t)((data >> 24) & 0xFF);   /* 数据字节 3（最高字节） */
    buf[4] = (uint8_t)((data >> 16) & 0xFF);   /* 数据字节 2 */
    buf[5] = (uint8_t)((data >> 8) & 0xFF);    /* 数据字节 1 */
    buf[6] = (uint8_t)(data & 0xFF);           /* 数据字节 0（最低字节） */
    buf[7] = tmc2209_calc_crc(buf, 7);         /* CRC 校验 */

    /* 逐字节发送，等待每字节发送完成后再发下一字节 */
    for (index = 0; index < 8; index++)
    {
        USART_SendData(USART3, buf[index]);
        while (USART_GetFlagStatus(USART3, USART_FLAG_TC) != SET)
        {
            /* 等待发送完成标志 */
        }
    }
}

/*
 * 【函数】tmc2209_init
 * 【功能】初始化两颗 TMC2209 驱动器（地址 0 和 1）
 * 【执行流程】
 *   1. 初始化 USART3（PB10=TX, PB11=RX, 115200bps, 仅发送模式）
 *   2. 等待 100ms 让驱动器内部电源稳定
 *   3. 向地址 0 和 1 的驱动器分别写入三个寄存器
 *   4. 关闭 USART3，释放串口资源
 * 【寄存器配置详解】
 *   IHOLD_IRUN (0x10)：
 *     - bit[4:0]   = IHOLD = 8   （保持电流，约占最大电流的 25%）
 *     - bit[12:8]  = IRUN  = 16  （运行电流，最大电流）
 *     - bit[16:15] = IHOLDDELAY = 1（电流衰减延时，单位 2^18 时钟）
 *
 *   CHOPCONF (0x6C)：
 *     - bit[27:24] = MRES = 0    （微步分辨率，0=256 细分）
 *     - bit[7:4]   = HSTRT = 4   （斩波器启动值）
 *     - bit[2:0]   = HEND = 3    （斩波器结束值）
 *     - 实际细分由 MRES 决定：2^(8-MRES)
 *
 *   TPWMTHRS (0x13)：
 *     - 值 = 500，当步进速度低于此门限值时自动切换到静音模式
 */
void tmc2209_init(void)
{
    GPIO_InitTypeDef gpio_init_structure;
    USART_InitTypeDef usart_init_structure;

    /* 打开 GPIOB 与 USART3 时钟 */
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_USART3, ENABLE);

    /* PB10 配置为 USART3_TX（复用推挽输出） */
    gpio_init_structure.GPIO_Pin = GPIO_Pin_10;
    gpio_init_structure.GPIO_Speed = GPIO_Speed_50MHz;
    gpio_init_structure.GPIO_Mode = GPIO_Mode_AF_PP;
    GPIO_Init(GPIOB, &gpio_init_structure);

    /* PB11 配置为 USART3_RX（浮空输入）。当前仅发送模式，但保留引脚配置 */
    gpio_init_structure.GPIO_Pin = GPIO_Pin_11;
    gpio_init_structure.GPIO_Mode = GPIO_Mode_IN_FLOATING;
    GPIO_Init(GPIOB, &gpio_init_structure);

    /* USART3 参数：115200bps, 8N1, 仅发送模式（不需要接收中断） */
    usart_init_structure.USART_BaudRate = 115200;
    usart_init_structure.USART_WordLength = USART_WordLength_8b;
    usart_init_structure.USART_StopBits = USART_StopBits_1;
    usart_init_structure.USART_Parity = USART_Parity_No;
    usart_init_structure.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    usart_init_structure.USART_Mode = USART_Mode_Tx;   /* 仅发送 */
    USART_Init(USART3, &usart_init_structure);
    USART_Cmd(USART3, ENABLE);

    /* 等待驱动器内部电源和寄存器稳定 */
    delay_ms(100);

    /*
     * 配置 0 号驱动器（地址 0）
     * IHOLD_IRUN：保持电流=8, 运行电流=16, 延时=1
     * CHOPCONF：细分=16（MRES=0 时默认256细分，此处 HSTRT/HEND 控制斩波）
     * TPWMTHRS：静音门限=500
     */
    tmc2209_write_reg(0x00, 0x10, (1UL << 16) | (16UL << 8) | 8UL);
    tmc2209_write_reg(0x00, 0x6C, (0UL << 24) | (4UL << 4) | 3UL);
    tmc2209_write_reg(0x00, 0x13, 500UL);

    /* 配置 1 号驱动器（地址 1），参数与 0 号相同 */
    tmc2209_write_reg(0x01, 0x10, (1UL << 16) | (16UL << 8) | 8UL);
    tmc2209_write_reg(0x01, 0x6C, (0UL << 24) | (4UL << 4) | 3UL);
    tmc2209_write_reg(0x01, 0x13, 500UL);

    /* 等待最后一次寄存器写入被驱动器接收处理 */
    delay_ms(50);

    /* 初始化完成，关闭 USART3 以避免与后续其他用途冲突 */
    USART_Cmd(USART3, DISABLE);
}

/*
 * ============================================================================
 * 文件名：gpio.c
 * ============================================================================
 * 【文件功能】系统所有 GPIO 引脚的初始化配置，是整个硬件的"引脚地图"
 * 【在系统中的角色】
 *   本文件是系统启动后最先调用的硬件初始化函数之一。
 *   调用链：main.c → GPIO_Configuration() → 配置所有外设引脚
 *   所有外设（DW1000、USART2、I2C1、CAN1、拨码开关、LED）的引脚
 *   都在这里统一初始化，避免引脚冲突和遗漏。
 * 【引脚分配总览】
 *   DW1000 UWB 芯片：
 *     PA0  — RST（复位，开漏输出）
 *     PA4  — NSS/SPI_CS（片选，推挽输出，低电平选中）
 *     PA5  — SPI1_SCK（时钟，复用功能）
 *     PA6  — SPI1_MISO（主入从出，复用功能，上拉）
 *     PA7  — SPI1_MOSI（主出从入，复用功能）
 *     PB5  — IRQ（中断输入，下拉，上升沿触发 EXTI5）
 *   USART2（调试串口）：
 *     PA2  — TX（复用功能，上拉）
 *     PA3  — RX（复用功能）
 *   I2C1（OLED 显示屏，备用）：
 *     PB6  — SCL（开漏输出）
 *     PB7  — SDA（开漏输出）
 *   CAN1 总线：
 *     PB8  — RX（复用功能，上拉）
 *     PB9  — TX（复用功能，上拉）
 *   拨码开关（8 位，上拉输入，开关闭合=低电平）：
 *     PB1, PB2, PB10~PB15
 *   LED 指示灯（推挽输出，低电平点亮）：
 *     PA15 — LED1
 *     PB3  — LED3
 *     PB4  — LED2
 *   未使用引脚：配置为模拟输入以降低功耗
 * ============================================================================
 */
#include "gpio.h"

/*
 * 【函数】GPIO_Configuration
 * 【功能】初始化系统所有 GPIO 引脚
 * 【调用时机】系统启动后，在 DW1000 初始化之前调用
 * 【使能的时钟】GPIOA、GPIOB、GPIOC 的 AHB1 时钟
 * 【配置顺序】
 *   1. DW1000 相关引脚（RST、NSS、SPI、IRQ）
 *   2. USART2 引脚（调试串口）
 *   3. I2C1 引脚（OLED）
 *   4. CAN1 引脚
 *   5. 拨码开关引脚
 *   6. LED 引脚
 *   7. 未使用引脚（模拟输入，省电）
 */
void GPIO_Configuration(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;

    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOA, ENABLE);
    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOB, ENABLE);
    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOC, ENABLE);

    /* ===== DW1000 复位引脚 - PA0 =====
     * 开漏输出（Open-Drain）：拉低=复位，释放=高阻态（外部上拉拉高）
     * DW1000 的 RSTN 引脚是低电平有效，开漏输出可以避免电源冲突 */
    GPIO_InitStructure.GPIO_Pin = DW_RESET_Pin;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_OUT;
    GPIO_InitStructure.GPIO_OType = GPIO_OType_OD;
    GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_NOPULL;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_2MHz;
    GPIO_Init(DW_RESET_GPIO_Port, &GPIO_InitStructure);

    /* ===== DW1000 片选引脚 - PA4 =====
     * 推挽输出：软件手动控制（SPI 用软件 NSS，不用硬件自动控制）
     * 拉低=选中 DW1000，拉高=释放。初始状态必须为高（未选中） */
    GPIO_InitStructure.GPIO_Pin = DW_NSS_Pin;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_OUT;
    GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;
    GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_NOPULL;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(DW_NSS_GPIO_Port, &GPIO_InitStructure);
    GPIO_SetBits(DW_NSS_GPIO_Port, DW_NSS_Pin); /* NSS high = deselected */

    /* ===== DW1000 SPI 引脚 - PA5(SCK), PA6(MISO), PA7(MOSI) =====
     * 复用功能（Alternate Function）：引脚由 SPI1 外设控制
     * PA5=SCK（时钟），PA6=MISO（主入从出），PA7=MOSI（主出从入）
     * MISO 配置上拉：空闲时保持高电平，避免浮空输入产生噪声 */
    GPIO_PinAFConfig(GPIOA, GPIO_PinSource5, GPIO_AF_SPI1);
    GPIO_PinAFConfig(GPIOA, GPIO_PinSource6, GPIO_AF_SPI1);
    GPIO_PinAFConfig(GPIOA, GPIO_PinSource7, GPIO_AF_SPI1);

    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_5 | GPIO_Pin_7; /* SCK, MOSI 推挽输出 */
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF;
    GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;
    GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_NOPULL;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_6; /* MISO 上拉输入 */
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF;
    GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;
    GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_UP;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    /* ===== DW1000 中断引脚 - PB5 =====
     * 输入模式，下拉电阻：空闲时保持低电平
     * DW1000 发送/接收完成时拉高 PB5，触发 EXTI5 上升沿中断
     * EXTI5 的中断处理在 port.c 的 EXTI9_5_IRQHandler() 中 */
    GPIO_InitStructure.GPIO_Pin = DW_IRQn_Pin;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IN;
    GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_DOWN;
    GPIO_Init(DW_IRQn_GPIO_Port, &GPIO_InitStructure);

    /* ===== USART2 调试串口 - PA2(TX), PA3(RX) =====
     * 复用功能：引脚由 USART2 外设控制
     * TX 配置上拉：空闲时保持高电平（UART 空闲=高电平）
     * RX 不需要上拉：由发送端驱动 */
    GPIO_PinAFConfig(GPIOA, GPIO_PinSource2, GPIO_AF_USART2);
    GPIO_PinAFConfig(GPIOA, GPIO_PinSource3, GPIO_AF_USART2);

    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_2; /* TX 上拉 */
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF;
    GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;
    GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_UP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_3; /* RX 无上拉 */
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF;
    GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;
    GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_NOPULL;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    /* ===== I2C1（OLED 显示屏）- PB6(SCL), PB7(SDA) =====
     * 开漏输出：I2C 协议要求开漏 + 外部上拉电阻
     * 本项目中 I2C 仅用于 OLED 显示屏，UWB 核心功能不依赖此接口 */
    GPIO_PinAFConfig(GPIOB, GPIO_PinSource6, GPIO_AF_I2C1);
    GPIO_PinAFConfig(GPIOB, GPIO_PinSource7, GPIO_AF_I2C1);

    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_6 | GPIO_Pin_7;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF;
    GPIO_InitStructure.GPIO_OType = GPIO_OType_OD;
    GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_NOPULL;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOB, &GPIO_InitStructure);

    /* ===== CAN1 总线 - PB8(RX), PB9(TX) =====
     * 复用功能：引脚由 CAN1 外设控制
     * 上拉电阻：CAN 总线空闲时为隐性电平（高电平） */
    GPIO_PinAFConfig(GPIOB, GPIO_PinSource8, GPIO_AF_CAN1);
    GPIO_PinAFConfig(GPIOB, GPIO_PinSource9, GPIO_AF_CAN1);

    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_8 | GPIO_Pin_9;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF;
    GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;
    GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_UP;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOB, &GPIO_InitStructure);

    /* ===== 拨码开关（8 位）- PB1,PB2,PB10~PB15 =====
     * 上拉输入：开关闭合=低电平（0），断开=高电平（1）
     * 拨码开关用于配置设备角色（TAG/ANCHOR）和通信参数
     * 读取方式：dw_main.c 中用 switch_is_on() 宏读取各开关状态 */
    GPIO_InitStructure.GPIO_Pin = SW1_Pin | SW2_Pin | SW3_Pin | SW4_Pin |
                                  SW5_Pin | SW6_Pin | SW7_Pin | SW8_Pin;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IN;
    GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_UP;
    GPIO_Init(SW_GPIO_Port, &GPIO_InitStructure);

    /* ===== LED 指示灯（推挽输出，低电平点亮）=====
     * LED1=PA15, LED2=PB4, LED3=PB3
     * 用于指示系统状态：初始化中、测距正常、错误等 */
    GPIO_InitStructure.GPIO_Pin = LED1_Pin;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_OUT;
    GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;
    GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_NOPULL;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_2MHz;
    GPIO_Init(LED1_GPIO_Port, &GPIO_InitStructure);

    /* LED2 - PB4 Output Push-Pull */
    GPIO_InitStructure.GPIO_Pin = LED2_Pin;
    GPIO_Init(LED2_GPIO_Port, &GPIO_InitStructure);

    /* LED3 - PB3 Output Push-Pull */
    GPIO_InitStructure.GPIO_Pin = LED3_Pin;
    GPIO_Init(LED3_GPIO_Port, &GPIO_InitStructure);

    /* ===== 未使用引脚 → 模拟输入模式 =====
     * 配置为模拟输入可以降低功耗（避免浮空输入的上下拉电流）
     * PC13/14/15、PA1/8/9/10/11/12、PB0 */
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_13 | GPIO_Pin_14 | GPIO_Pin_15;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AN;
    GPIO_Init(GPIOC, &GPIO_InitStructure);

    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_1 | GPIO_Pin_8 | GPIO_Pin_9 |
                                  GPIO_Pin_10 | GPIO_Pin_11 | GPIO_Pin_12;
    GPIO_Init(GPIOA, &GPIO_InitStructure);

    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_0;
    GPIO_Init(GPIOB, &GPIO_InitStructure);
}

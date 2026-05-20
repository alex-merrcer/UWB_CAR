/*
 * ============================================================================
 * 文件名：gpio.h
 * ============================================================================
 * 【文件功能】GPIO 引脚定义头文件，定义所有外设引脚的宏（引脚号 + 端口）
 * 【在系统中的角色】
 *   被 gpio.c、led.c、port.c、deca_spi.c 等模块包含。
 *   将所有引脚定义集中在一个文件中，便于硬件修改时统一调整。
 * 【引脚分组】
 *   DW_RESET / DW_NSS / DW_IRQn — DW1000 UWB 芯片控制引脚
 *   SW1~SW8 — 8 位拨码开关（配置设备角色和通信参数）
 *   LED1~LED3 — 状态指示灯
 * ============================================================================
 */
#ifndef __GPIO_H
#define __GPIO_H

#include "stm32f4xx.h"

/* ===== DW1000 UWB 芯片引脚 ===== */
#define DW_RESET_Pin        GPIO_Pin_0      /* PA0 — 复位（低电平有效） */
#define DW_RESET_GPIO_Port  GPIOA
#define DW_NSS_Pin          GPIO_Pin_4      /* PA4 — SPI 片选（低电平选中） */
#define DW_NSS_GPIO_Port    GPIOA
#define DW_IRQn_Pin         GPIO_Pin_5      /* PB5 — 中断输出（上升沿触发） */
#define DW_IRQn_GPIO_Port   GPIOB

/* ===== 拨码开关引脚（全部在 GPIOB，上拉输入） ===== */
#define SW1_Pin             GPIO_Pin_15     /* 拨码开关 1 */
#define SW2_Pin             GPIO_Pin_14     /* 拨码开关 2 */
#define SW3_Pin             GPIO_Pin_13     /* 拨码开关 3 */
#define SW4_Pin             GPIO_Pin_12     /* 拨码开关 4 */
#define SW5_Pin             GPIO_Pin_11     /* 拨码开关 5 */
#define SW6_Pin             GPIO_Pin_10     /* 拨码开关 6 */
#define SW7_Pin             GPIO_Pin_2      /* 拨码开关 7 */
#define SW8_Pin             GPIO_Pin_1      /* 拨码开关 8 */
#define SW_GPIO_Port        GPIOB

/* ===== LED 指示灯引脚（推挽输出，低电平点亮） ===== */
#define LED1_Pin            GPIO_Pin_15     /* PA15 — LED1 */
#define LED1_GPIO_Port      GPIOA
#define LED2_Pin            GPIO_Pin_4      /* PB4 — LED2 */
#define LED2_GPIO_Port      GPIOB
#define LED3_Pin            GPIO_Pin_3      /* PB3 — LED3 */
#define LED3_GPIO_Port      GPIOB

void GPIO_Configuration(void);

#endif

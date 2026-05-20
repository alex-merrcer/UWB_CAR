/*
 * ============================================================================
 * 文件名：drive_hw.h
 * ============================================================================
 * 【文件功能】步进电机和编码器的硬件引脚映射定义
 * 【在系统中的角色】
 *   被 stepper.c 和 encoder_feedback.c 包含，提供统一的引脚/定时器定义。
 *   修改硬件接线时只需改这一个文件，无需改动控制逻辑代码。
 * 【硬件连接】
 *   步进电机（TMC2209 驱动）：
 *     - 左轮：PC0=STEP, PC1=DIR
 *     - 右轮：PC2=STEP, PC3=DIR
 *     - 使能：PC4（低电平有效）
 *   编码器（正交编码模式）：
 *     - 左轮：TIM3, PA6=A相, PA7=B相
 *     - 右轮：TIM4, PB6=A相, PB7=B相
 * ============================================================================
 */
#ifndef __DRIVE_HW_H
#define __DRIVE_HW_H

#include "stm32f10x.h"

/* ===== 步进电机引脚定义（TMC2209 Step/Dir/Enable） ===== */
/* 左右轮的 STEP/DIR/ENABLE 全部在 GPIOC 上 */
#define DRIVE_STEP_GPIO_PORT        GPIOC
#define DRIVE_LEFT_STEP_PIN         GPIO_Pin_0    /* 左轮脉冲引脚 */
#define DRIVE_LEFT_DIR_PIN          GPIO_Pin_1    /* 左轮方向引脚 */
#define DRIVE_RIGHT_STEP_PIN        GPIO_Pin_2    /* 右轮脉冲引脚 */
#define DRIVE_RIGHT_DIR_PIN         GPIO_Pin_3    /* 右轮方向引脚 */
#define DRIVE_ENABLE_PIN            GPIO_Pin_4    /* 驱动使能引脚（低电平有效） */

/* ===== 编码器定时器与引脚定义（正交编码模式） ===== */
/* 左轮编码器使用 TIM3，引脚在 GPIOA */
#define DRIVE_LEFT_ENCODER_TIMER    TIM3
#define DRIVE_LEFT_ENCODER_PORT     GPIOA
#define DRIVE_LEFT_ENCODER_PIN_A    GPIO_Pin_6    /* 左轮编码器 A 相 */
#define DRIVE_LEFT_ENCODER_PIN_B    GPIO_Pin_7    /* 左轮编码器 B 相 */

/* 右轮编码器使用 TIM4，引脚在 GPIOB */
#define DRIVE_RIGHT_ENCODER_TIMER   TIM4
#define DRIVE_RIGHT_ENCODER_PORT    GPIOB
#define DRIVE_RIGHT_ENCODER_PIN_A   GPIO_Pin_6    /* 右轮编码器 A 相 */
#define DRIVE_RIGHT_ENCODER_PIN_B   GPIO_Pin_7    /* 右轮编码器 B 相 */

#endif

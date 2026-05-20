/*
 * ============================================================================
 * 文件名：gy95.h
 * ============================================================================
 * 【文件功能】GY95 姿态传感器（IMU）驱动接口定义
 * 【在系统中的角色】
 *   被 sensor_data.c 包含，提供偏航角（yaw）读取能力。
 *   GY95 通过软件 I2C 与 STM32 通信，输出 0.01° 精度的偏航角。
 *   调用链：main → gy95_poll() → I2C 读取 → 更新全局姿态变量
 * 【核心接口】
 *   - Gy_Init()           — 初始化 GY95，设置输出速率
 *   - gy95_poll()          — 周期轮询，读取最新偏航角
 *   - gy95_zero_reference() — 将当前航向设为零点
 *   - GY95_now()           — 获取 [0, 360) 范围的相对航向
 *   - GY95_now_180()       — 获取 [-180, 180] 范围的相对航向
 * 【硬件连接】
 *   PB12 = SCL（软件 I2C 时钟线）
 *   PB13 = SDA（软件 I2C 数据线）
 *   PB5  = INT（中断引脚，当前未使用）
 * ============================================================================
 */
#ifndef __GY95_H
#define __GY95_H

#include "sys.h"

/* ===== GY95 软件 I2C GPIO 定义 ===== */
#define GY95_GPIO_PORT    GPIOB
#define GY95_SCL_GPIO_PIN GPIO_Pin_12   /* I2C 时钟线 */
#define GY95_SDA_GPIO_PIN GPIO_Pin_13   /* I2C 数据线 */
#define GY95_INT_GPIO_PIN GPIO_Pin_5    /* 中断引脚（预留，当前未使用） */

/* 软件 I2C 位操作宏（直接操作 GPIO 寄存器，速度更快） */
#define SCL_H()    (GY95_GPIO_PORT->BSRR = GY95_SCL_GPIO_PIN)   /* SCL 拉高 */
#define SCL_L()    (GY95_GPIO_PORT->BRR = GY95_SCL_GPIO_PIN)    /* SCL 拉低 */
#define SDA_H()    (GY95_GPIO_PORT->BSRR = GY95_SDA_GPIO_PIN)   /* SDA 拉高 */
#define SDA_L()    (GY95_GPIO_PORT->BRR = GY95_SDA_GPIO_PIN)    /* SDA 拉低 */
#define SCL_READ() GPIO_ReadInputDataBit(GY95_GPIO_PORT, GY95_SCL_GPIO_PIN) /* 读 SCL 电平 */
#define SDA_READ() GPIO_ReadInputDataBit(GY95_GPIO_PORT, GY95_SDA_GPIO_PIN) /* 读 SDA 电平 */

/*
 * 【结构体】Gy95Data_t — GY95 数据缓存
 * 【字段说明】
 *   raw_yaw_deg      — 原始偏航角（0~360°），直接从传感器读取
 *   relative_yaw_deg — 相对偏航角（-180~180°），减去零点后的值
 *   ready            — 数据有效标志（1=有效）
 *   fault            — 通信故障标志（1=故障）
 *   update_time_ms   — 最后一次更新的时间戳（毫秒）
 */
typedef struct
{
    float raw_yaw_deg;          /* 原始偏航角（0~360°） */
    float relative_yaw_deg;     /* 相对偏航角（-180~180°） */
    uint8_t ready;              /* 数据有效标志 */
    uint8_t fault;              /* 通信故障标志 */
    uint32_t update_time_ms;    /* 最后更新时间戳 */
} Gy95Data_t;

void GY95_input_Int(void);      /* 配置中断引脚（预留） */
void I2C_GY95_GPIO_Config(void); /* 配置软件 I2C GPIO */
void Gy_Init(void);              /* 初始化 GY95 模块 */
void gy95_zero_reference(void);  /* 将当前航向设为零点 */
float GY95_start(void);          /* 首次读取并建立零参考 */
float GY95_now(void);            /* 获取 [0, 360) 相对航向 */
float GY95_now_180(void);        /* 获取 [-180, 180] 相对航向 */
void gy95_poll(uint32_t now_ms); /* 周期轮询更新 */
uint8_t gy95_get_data(Gy95Data_t *data); /* 获取完整数据快照 */
u8 Single_WriteI2C_byte(u8 slave_address, u8 reg_address, u8 data); /* I2C 写单字节 */
u8 Single_ReadI2C(u8 slave_address, u8 reg_address, u8 *reg_data, u8 length); /* I2C 读多字节 */

#endif

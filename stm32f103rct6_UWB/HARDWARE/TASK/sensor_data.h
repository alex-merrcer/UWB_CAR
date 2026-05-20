/*
 * ============================================================================
 * 文件名：sensor_data.h
 * ============================================================================
 * 【文件功能】传感器采样缓存接口定义
 * 【在系统中的角色】
 *   被 pose_estimator.c 和 telemetry.c 包含，提供统一的传感器数据访问。
 *   内部周期性采样 GY95 IMU 和 ADC 气体传感器。
 * 【数据来源】
 *   - yaw_deg / raw_yaw_deg — 来自 GY95 IMU（软件 I2C）
 *   - gas_adc_value         — 来自 ADC 气体传感器
 * 【核心接口】
 *   - sensor_data_init()  — 初始化传感器缓存
 *   - sensor_process()    — 周期采样（主循环调用）
 *   - sensor_data_get()   — 获取传感器数据快照
 * ============================================================================
 */
#ifndef __SENSOR_DATA_H
#define __SENSOR_DATA_H

#include "sys.h"

/*
 * 【结构体】SensorData_t — 传感器采样数据缓存
 * 【字段说明】
 *   gas_adc_value   — 气体传感器 ADC 原始值（12 位，0~4095）
 *   yaw_deg         — GY95 相对航向角（度，经过零偏校正）
 *   raw_yaw_deg     — GY95 原始航向角（度，未校正）
 *   yaw_valid       — 航向有效标志（1=IMU 数据正常）
 *   update_time_ms  — 最后更新时间戳
 */
typedef struct
{
    uint16_t gas_adc_value;      /* 气体传感器 ADC 值 */
    float yaw_deg;               /* 相对航向角（°） */
    float raw_yaw_deg;           /* 原始航向角（°） */
    uint8_t yaw_valid;           /* 航向有效标志 */
    uint32_t update_time_ms;     /* 最后更新时间 */
} SensorData_t;

void sensor_data_init(void);
void sensor_process(uint32_t now_ms);
const SensorData_t *sensor_data_get(void);

#endif

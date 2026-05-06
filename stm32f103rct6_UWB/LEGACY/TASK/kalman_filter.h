#ifndef __KALMAN_FILTER_H
#define __KALMAN_FILTER_H

#include "sys.h"

// 一阶低通滤波器结构体
typedef struct {
    float alpha;       // 滤波系数 (0-1)，越大响应越快但噪声大
    float last_val;   // 上一次的滤波值
    uint8_t init_flag; // 初始化标志
} LowPassFilter_t;

// 函数声明
void low_pass_filter_init(LowPassFilter_t *filter, float alpha);
float low_pass_filter_update(LowPassFilter_t *filter, float new_val);

// 传感器数据融合函数
void sensor_fusion(float *x, float *y, float *yaw, float uwb_x, float uwb_y, uint8_t uwb_valid, float gyro_yaw);

#endif


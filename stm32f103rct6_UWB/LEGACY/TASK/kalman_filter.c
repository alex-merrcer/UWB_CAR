/* 先包含 STM32F10x 设备头文件，确保选中目标设备，避免 kalman_filter.h 中的依赖警告 */
#include "stm32f10x.h"
#include "kalman_filter.h"

/**********************************************************
* @funcName ：low_pass_filter_init
* @brief    ：初始化一阶低通滤波器
* @param    ：LowPassFilter_t *filter - 滤波器指针
* @param    ：float alpha - 滤波系数 (0-1)，越大响应越快但噪声大
* @retval   ：void
* @details  ：初始化滤波器状态
************************************************************/
void low_pass_filter_init(LowPassFilter_t *filter, float alpha)
{
    filter->alpha = alpha;
    filter->last_val = 0.0f;
    filter->init_flag = 0;
}

/**********************************************************
* @funcName ：low_pass_filter_update
* @brief    ：更新一阶低通滤波器
* @param    ：LowPassFilter_t *filter - 滤波器指针
* @param    ：float new_val - 新的观测值
* @retval   ：float - 滤波后的值
* @details  ：使用公式 y = alpha*new_val + (1-alpha)*last_val
************************************************************/
float low_pass_filter_update(LowPassFilter_t *filter, float new_val)
{
    if (filter->init_flag == 0) {
        filter->last_val = new_val;
        filter->init_flag = 1;
        return new_val;
    }
    
    float filtered_val = filter->alpha * new_val + (1.0f - filter->alpha) * filter->last_val;
    filter->last_val = filtered_val;
    return filtered_val;
}

/**********************************************************
* @funcName ：sensor_fusion
* @brief    ：传感器数据融合函数
* @param    ：float *x, *y, *yaw - 输出融合结果
* @param    ：float uwb_x, uwb_y - UWB观测值
* @param    ：uint8_t uwb_valid - UWB数据有效性
* @param    ：float gyro_yaw - 陀螺仪偏航角
* @retval   ：void
* @details  ：UWB数据直接使用（模块已滤波），偏航角使用低通滤波
************************************************************/
void sensor_fusion(float *x, float *y, float *yaw, float uwb_x, float uwb_y, uint8_t uwb_valid, float gyro_yaw)
{
    static LowPassFilter_t yaw_filter;
    static uint8_t init_flag = 0;
    static float last_x = 0.0f;
    static float last_y = 0.0f;
    
    if (init_flag == 0) {
        low_pass_filter_init(&yaw_filter, 0.1f);
        init_flag = 1;
    }
    
    // 位置融合：UWB数据有效时直接使用，否则保持上一次的值
    if (uwb_valid) {
        *x = uwb_x;
        *y = uwb_y;
        last_x = uwb_x;
        last_y = uwb_y;
    } else {
        *x = last_x;
        *y = last_y;
    }
    
    // 偏航角融合：使用低通滤波平滑陀螺仪数据
    *yaw = low_pass_filter_update(&yaw_filter, gyro_yaw);
}

/*
 * ============================================================================
 * 文件名：pid_controller.h
 * ============================================================================
 * 【文件功能】通用 PID 控制器接口定义
 * 【在系统中的角色】
 *   被 navigator.c 包含，提供距离 PID 和航向 PID 两个控制环。
 *   通用设计，也可用于其他需要 PID 控制的场景。
 * 【PID 算法公式】
 *   output = Kp × error + Ki × ∫error·dt + Kd × d(error)/dt
 * 【核心接口】
 *   - pid_init()               — 初始化 PID 参数
 *   - pid_set_limits()         — 设置输出限幅
 *   - pid_set_integral_limits() — 设置积分限幅
 *   - pid_reset()              — 重置 PID 状态
 *   - pid_update()             — 更新 PID（输入误差值）
 *   - pid_update_measurement() — 更新 PID（输入设定值和测量值）
 * ============================================================================
 */
#ifndef __PID_CONTROLLER_H
#define __PID_CONTROLLER_H

#include "sys.h"

/*
 * 【结构体】PIDController_t — PID 控制器运行时状态
 * 【字段说明】
 *   kp, ki, kd       — PID 增益参数
 *   integral         — 积分累积值
 *   previous_error   — 上一次误差（用于计算微分项）
 *   output_min/max   — 输出限幅范围
 *   integral_min/max — 积分限幅范围（防积分饱和）
 *   initialized      — 首次更新标志（1=已初始化，避免微分项突跳）
 */
typedef struct
{
    float kp;               /* 比例增益 */
    float ki;               /* 积分增益 */
    float kd;               /* 微分增益 */
    float integral;         /* 积分累积值 */
    float previous_error;   /* 上一次误差 */
    float output_min;       /* 输出下限 */
    float output_max;       /* 输出上限 */
    float integral_min;     /* 积分下限 */
    float integral_max;     /* 积分上限 */
    uint8_t initialized;    /* 首次更新标志 */
} PIDController_t;

void pid_init(PIDController_t *pid, float kp, float ki, float kd);
void pid_set_limits(PIDController_t *pid, float output_min, float output_max);
void pid_set_integral_limits(PIDController_t *pid, float integral_min, float integral_max);
void pid_reset(PIDController_t *pid);
float pid_update(PIDController_t *pid, float error, float dt_s);
float pid_update_measurement(PIDController_t *pid, float setpoint, float measurement, float dt_s);

#endif

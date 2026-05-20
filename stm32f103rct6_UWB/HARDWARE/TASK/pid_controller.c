/*
 * ============================================================================
 * 文件名：pid_controller.c
 * ============================================================================
 * 【文件功能】通用 PID 控制器实现
 * 【在系统中的角色】
 *   实现标准位置式 PID 算法，含积分限幅和输出限幅。
 *   被 navigator.c 用于距离环和航向环两个控制回路。
 * 【算法详解】
 *   1. 积分项：integral += error × dt，带限幅防止积分饱和
 *   2. 微分项：derivative = (error - previous_error) / dt
 *   3. 输出：output = Kp×error + Ki×integral + Kd×derivative
 *   4. 输出限幅：钳制到 [output_min, output_max]
 * 【防突跳机制】
 *   首次更新时只记录误差，不计算微分项，避免从 0 到当前误差的突跳
 * ============================================================================
 */
#include "pid_controller.h"

/*
 * 【函数】pid_clampf
 * 【功能】浮点数限幅（内部工具函数）
 */
static float pid_clampf(float value, float min_value, float max_value)
{
    if (value < min_value)
    {
        return min_value;
    }
    if (value > max_value)
    {
        return max_value;
    }
    return value;
}

/*
 * 【函数】pid_init
 * 【功能】初始化 PID 控制器
 * 【参数】pid — 控制器实例，kp/ki/kd — PID 增益
 * 【默认值】输出限幅 [-1, 1]，积分限幅 [-1, 1]
 */
void pid_init(PIDController_t *pid, float kp, float ki, float kd)
{
    if (pid == 0)
    {
        return;
    }

    pid->kp = kp;
    pid->ki = ki;
    pid->kd = kd;
    pid->integral = 0.0f;          /* 积分清零 */
    pid->previous_error = 0.0f;    /* 上次误差清零 */
    pid->output_min = -1.0f;       /* 默认输出下限 */
    pid->output_max = 1.0f;        /* 默认输出上限 */
    pid->integral_min = -1.0f;     /* 默认积分下限 */
    pid->integral_max = 1.0f;      /* 默认积分上限 */
    pid->initialized = 0U;         /* 标记为未初始化 */
}

/*
 * 【函数】pid_set_limits
 * 【功能】设置 PID 输出限幅范围
 * 【参数】output_min — 输出下限，output_max — 输出上限
 */
void pid_set_limits(PIDController_t *pid, float output_min, float output_max)
{
    if (pid == 0)
    {
        return;
    }

    pid->output_min = output_min;
    pid->output_max = output_max;
}

/*
 * 【函数】pid_set_integral_limits
 * 【功能】设置积分限幅范围（防止积分饱和）
 * 【参数】integral_min — 积分下限，integral_max — 积分上限
 */
void pid_set_integral_limits(PIDController_t *pid, float integral_min, float integral_max)
{
    if (pid == 0)
    {
        return;
    }

    pid->integral_min = integral_min;
    pid->integral_max = integral_max;
}

/*
 * 【函数】pid_reset
 * 【功能】重置 PID 控制器状态（积分、上次误差、初始化标志）
 * 【使用场景】目标切换、停车后、模式切换时调用
 */
void pid_reset(PIDController_t *pid)
{
    if (pid == 0)
    {
        return;
    }

    pid->integral = 0.0f;
    pid->previous_error = 0.0f;
    pid->initialized = 0U;
}

/*
 * 【函数】pid_update
 * 【功能】PID 更新（直接输入误差值）
 * 【参数】pid — 控制器实例，error — 当前误差，dt_s — 控制周期（秒）
 * 【返回】PID 输出值（经限幅）
 * 【算法步骤】
 *   1. 首次更新：仅记录误差，不计算微分（避免突跳）
 *   2. 积分累积：integral += error × dt，带限幅
 *   3. 微分计算：derivative = (error - previous_error) / dt
 *   4. 输出计算：output = Kp×error + Ki×integral + Kd×derivative
 *   5. 输出限幅
 */
float pid_update(PIDController_t *pid, float error, float dt_s)
{
    float derivative = 0.0f;
    float output;

    if (pid == 0)
    {
        return 0.0f;
    }

    /* 防止 dt 为零或负数，默认使用 20ms */
    if (dt_s <= 0.0f)
    {
        dt_s = 0.02f;
    }

    /* 首次更新时只记录初始误差，避免导数项突跳 */
    if (!pid->initialized)
    {
        pid->previous_error = error;
        pid->initialized = 1U;
    }

    /* 积分项累积，带限幅防饱和 */
    pid->integral += error * dt_s;
    pid->integral = pid_clampf(pid->integral, pid->integral_min, pid->integral_max);

    /* 微分项：误差变化率 */
    derivative = (error - pid->previous_error) / dt_s;

    /* PID 输出 = 比例 + 积分 + 微分 */
    output = (pid->kp * error) + (pid->ki * pid->integral) + (pid->kd * derivative);

    /* 输出限幅 */
    output = pid_clampf(output, pid->output_min, pid->output_max);

    /* 记录本次误差，供下次微分计算使用 */
    pid->previous_error = error;
    return output;
}

/*
 * 【函数】pid_update_measurement
 * 【功能】PID 更新（输入设定值和测量值）
 * 【参数】pid — 控制器实例，setpoint — 设定值，measurement — 测量值，dt_s — 控制周期
 * 【返回】PID 输出值
 * 【说明】内部计算 error = setpoint - measurement，然后调用 pid_update
 */
float pid_update_measurement(PIDController_t *pid, float setpoint, float measurement, float dt_s)
{
    return pid_update(pid, setpoint - measurement, dt_s);
}

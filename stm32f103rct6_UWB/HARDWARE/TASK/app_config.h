/*
 * ============================================================================
 * 文件名：app_config.h
 * ============================================================================
 * 【文件功能】控制器全局参数接口定义
 * 【在系统中的角色】
 *   集中管理所有可调参数，被 stepper.c、pid_controller.c、pose_estimator.c、
 *   navigator.c 等几乎所有模块读取。支持通过遥测接口运行时调参。
 * 【参数分类】
 *   1. 机械结构参数（轮半径、轮距、步进参数、编码器参数）
 *   2. 运动限速参数（最大线速度、最大角速度、加速度）
 *   3. 距离 PID 参数（导航用）
 *   4. 航向 PID 参数（导航用）
 *   5. 轮速 PI 参数（步进闭环用）
 *   6. 位姿估计滤波参数（低通滤波系数、跳跃检测）
 *   7. UWB 数据新鲜度阈值
 *   8. 调度周期与超时参数
 *   9. 到点判定与对准切换阈值
 *   10. 接近目标时的速度整形参数
 *   11. 堵转检测阈值
 * 【核心接口】
 *   - app_config_init()         — 初始化默认参数
 *   - app_config_get()          — 获取参数快照指针
 *   - app_config_set_geometry() — 运行时修改机械参数
 *   - app_config_set_encoder_reverse() — 设置编码器方向
 *   - app_config_set_wheel_speed_pi()  — 设置轮速 PI 参数
 * ============================================================================
 */
#ifndef __APP_CONFIG_H
#define __APP_CONFIG_H

#include "sys.h"

/*
 * 【结构体】AppConfig_t — 全局参数集合
 * 【说明】所有参数在 app_config_init() 中初始化默认值，
 *         部分参数可通过遥测接口运行时修改。
 */
typedef struct
{
    /* ---- 机械结构参数 ---- */
    float wheel_radius_m;            /* 驱动轮半径（m），默认 0.034 */
    float track_width_m;             /* 左右轮间距（m），默认 0.20 */
    float steps_per_rev;             /* 步进电机每圈步数（不含细分），默认 200 */
    float microsteps;                /* 细分数，默认 16 */
    uint16_t encoder_counts_per_rev; /* 编码器每圈脉冲数，默认 1024 */
    int8_t left_encoder_reverse;     /* 左编码器方向反转标志（0=正，1=反） */
    int8_t right_encoder_reverse;    /* 右编码器方向反转标志 */
    int8_t left_motor_reverse;       /* 左电机方向反转标志 */
    int8_t right_motor_reverse;      /* 右电机方向反转标志 */

    /* ---- 运动限速参数 ---- */
    float max_linear_mps;            /* 导航层最大线速度（m/s），默认 0.35 */
    float max_angular_rps;           /* 导航层最大角速度（rad/s），默认 2.20 */
    float max_wheel_linear_mps;      /* 轮速层最大线速度（m/s），默认 0.45 */
    float stepper_accel_steps_s2;    /* 步进加速度（步/s²），默认 4800 */

    /* ---- 距离 PID 参数（导航用，控制到目标点的距离误差） ---- */
    float distance_pid_kp;           /* 比例增益，默认 0.80 */
    float distance_pid_ki;           /* 积分增益，默认 0.05 */
    float distance_pid_kd;           /* 微分增益，默认 0.00 */

    /* ---- 航向 PID 参数（导航用，控制朝向目标的角度误差） ---- */
    float heading_pid_kp;            /* 比例增益，默认 0.035 */
    float heading_pid_ki;            /* 积分增益，默认 0.001 */
    float heading_pid_kd;            /* 微分增益，默认 0.0005 */

    /* ---- 轮速 PI 参数（步进闭环用，修正编码器测量的速度误差） ---- */
    float wheel_speed_kp;            /* 比例增益，默认 0.18 */
    float wheel_speed_ki;            /* 积分增益，默认 0.40 */
    float wheel_speed_integral_limit; /* 积分限幅，默认 1800 */
    float wheel_feedback_alpha;      /* 编码器低通滤波系数，默认 0.35 */

    /* ---- 位姿估计滤波参数 ---- */
    uint16_t pose_update_period_ms;  /* 位姿更新周期（ms），默认 20 */
    float pose_position_alpha;       /* 位置低通滤波系数，默认 0.35 */
    float pose_speed_alpha;          /* 速度低通滤波系数，默认 0.25 */
    float pose_yaw_alpha;            /* 航向低通滤波系数，默认 0.18 */
    float pose_jump_base_m;          /* 位置跳跃检测基础门限（m），默认 0.45 */
    float pose_jump_speed_mps;       /* 位置跳跃速度修正系数，默认 1.50 */
    uint16_t pose_hold_valid_ms;     /* 位置有效保持时间（ms），默认 600 */

    /* ---- UWB 数据新鲜度阈值 ---- */
    uint16_t uwb_stale_timeout_ms;   /* UWB 数据过期时间（ms），默认 500 */
    uint16_t uwb_fault_timeout_ms;   /* UWB 通信故障时间（ms），默认 1500 */

    /* ---- 调度周期与超时参数 ---- */
    uint16_t encoder_sample_period_ms;  /* 编码器采样周期（ms），默认 20 */
    uint16_t telemetry_period_ms;       /* 遥测上报周期（ms），默认 120 */
    uint16_t manual_drive_timeout_ms;   /* 手动驾驶超时（ms），默认 500 */
    uint16_t arrival_hold_ms;           /* 到点保持时间（ms），默认 300 */
    uint16_t waypoint_pause_ms;         /* 航点间暂停时间（ms），默认 150 */
    uint16_t motor_stall_timeout_ms;    /* 电机堵转检测超时（ms），默认 1200 */

    /* ---- 到点判定与对准切换阈值 ---- */
    float arrival_radius_m;          /* 到点判定半径（m），默认 0.15 */
    float final_accept_radius_m;     /* 最终接受半径（m），默认 0.08 */
    float align_enter_deg;           /* 进入对准模式的角度门限（°），默认 35 */
    float align_exit_deg;            /* 退出对准模式的角度门限（°），默认 15 */
    float align_min_correction_deg;  /* 最小修正角度（°），默认 4 */
    float align_min_angular_rps;     /* 最小对准角速度（rad/s），默认 0.25 */
    float heading_slowdown_deg;      /* 航向偏差减速门限（°），默认 20 */
    float target_stop_radius_m;      /* 目标停车半径（m），默认 0.05 */

    /* ---- 接近目标时的速度整形参数 ---- */
    float linear_slowdown_far_distance_m;   /* 远距离减速起始距离（m），默认 0.60 */
    float linear_slowdown_far_base_mps;     /* 远距离基础速度（m/s），默认 0.08 */
    float linear_slowdown_far_gain;         /* 远距离减速增益，默认 0.35 */
    float linear_slowdown_near_distance_m;  /* 近距离减速起始距离（m），默认 0.20 */
    float linear_slowdown_near_base_mps;    /* 近距离基础速度（m/s），默认 0.03 */
    float linear_slowdown_near_gain;        /* 近距离减速增益，默认 0.40 */

    /* ---- 堵转检测阈值 ---- */
    float stall_command_steps_s;     /* 堵转检测：指令步频门限（步/s），默认 200 */
    float stall_feedback_steps_s;    /* 堵转检测：反馈步频门限（步/s），默认 40 */
} AppConfig_t;

void app_config_init(void);
const AppConfig_t *app_config_get(void);
void app_config_set_geometry(uint16_t wheel_radius_mm, uint16_t track_width_mm, uint16_t encoder_counts_per_rev);
void app_config_set_encoder_reverse(int8_t left_reverse, int8_t right_reverse);
void app_config_set_wheel_speed_pi(uint16_t kp_milli, uint16_t ki_milli);

#endif

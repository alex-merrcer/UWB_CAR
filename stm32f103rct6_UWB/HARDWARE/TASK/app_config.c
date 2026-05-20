/*
 * ============================================================================
 * 文件名：app_config.c
 * ============================================================================
 * 【文件功能】控制器全局参数实现
 * 【在系统中的角色】
 *   提供 AppConfig_t 结构体的默认值初始化、只读访问和运行时修改接口。
 *   被 main.c 在启动时调用 app_config_init()，被所有控制模块通过
 *   app_config_get() 获取参数快照。
 * 【设计原则】
 *   - 参数集中管理，避免硬编码分散在各模块
 *   - 支持运行时调参（通过遥测接口）
 *   - 几何参数修改有非零保护，防止误写
 *   - 上位机使用千分值（milli）传参，内部转为浮点
 * ============================================================================
 */
#include "app_config.h"

/* 全局参数实例（唯一副本） */
static AppConfig_t g_app_config;

/*
 * 【函数】app_config_init
 * 【功能】初始化所有全局参数为默认值
 * 【调用时机】main() 中 board_init() 之后调用
 * 【参数分组说明】
 *   - 机械结构：轮半径 34mm，轮距 200mm，200 步/圈，16 细分
 *   - 运动限速：最大线速 0.35m/s，最大角速 2.2rad/s，加速度 4800 步/s²
 *   - 距离 PID：Kp=0.8, Ki=0.05, Kd=0（纯 PI 控制）
 *   - 航向 PID：Kp=0.035, Ki=0.001, Kd=0.0005
 *   - 轮速 PI：Kp=0.18, Ki=0.40, 积分限幅 1800
 *   - 位姿滤波：位置 α=0.35, 速度 α=0.25, 航向 α=0.18
 *   - UWB 超时：过期 500ms, 故障 1500ms
 *   - 调度周期：编码器 20ms, 遥测 120ms
 */
void app_config_init(void)
{
    /* ---- 机械结构默认值 ---- */
    g_app_config.wheel_radius_m = 0.034f;           /* 34mm 驱动轮半径 */
    g_app_config.track_width_m = 0.20f;              /* 200mm 轮距 */
    g_app_config.steps_per_rev = 200.0f;             /* 标准 1.8° 步进电机 */
    g_app_config.microsteps = 16.0f;                 /* 16 细分 */
    g_app_config.encoder_counts_per_rev = 1024U;     /* 1024 线编码器 */
    g_app_config.left_encoder_reverse = 0;           /* 左编码器正向 */
    g_app_config.right_encoder_reverse = 0;          /* 右编码器正向 */
    g_app_config.left_motor_reverse = 0;             /* 左电机正向 */
    g_app_config.right_motor_reverse = 0;            /* 右电机正向 */

    /* ---- 运动上限与加速度 ---- */
    g_app_config.max_linear_mps = 0.35f;             /* 导航最大线速 0.35m/s */
    g_app_config.max_angular_rps = 2.20f;            /* 导航最大角速 2.2rad/s */
    g_app_config.max_wheel_linear_mps = 0.45f;       /* 轮速层最大 0.45m/s */
    g_app_config.stepper_accel_steps_s2 = 4800.0f;   /* 步进加速度 4800 步/s² */

    /* ---- 导航用距离 PID 参数 ---- */
    g_app_config.distance_pid_kp = 0.80f;            /* 比例增益 */
    g_app_config.distance_pid_ki = 0.05f;            /* 积分增益 */
    g_app_config.distance_pid_kd = 0.0f;             /* 微分增益（未使用） */

    /* ---- 导航用航向 PID 参数 ---- */
    g_app_config.heading_pid_kp = 0.035f;            /* 比例增益 */
    g_app_config.heading_pid_ki = 0.0010f;           /* 积分增益 */
    g_app_config.heading_pid_kd = 0.0005f;           /* 微分增益 */

    /* ---- 轮速闭环 PI 参数 ---- */
    g_app_config.wheel_speed_kp = 0.18f;             /* 比例增益 */
    g_app_config.wheel_speed_ki = 0.40f;             /* 积分增益 */
    g_app_config.wheel_speed_integral_limit = 1800.0f; /* 积分限幅 */
    g_app_config.wheel_feedback_alpha = 0.35f;       /* 编码器低通滤波系数 */

    /* ---- 位姿估计滤波参数 ---- */
    g_app_config.pose_update_period_ms = 20U;        /* 20ms 更新周期（50Hz） */
    g_app_config.pose_position_alpha = 0.35f;        /* 位置低通系数 */
    g_app_config.pose_speed_alpha = 0.25f;           /* 速度低通系数 */
    g_app_config.pose_yaw_alpha = 0.18f;             /* 航向低通系数 */
    g_app_config.pose_jump_base_m = 0.45f;           /* 位置跳跃基础门限 */
    g_app_config.pose_jump_speed_mps = 1.50f;        /* 跳跃速度修正系数 */
    g_app_config.pose_hold_valid_ms = 600U;          /* 位置有效保持 600ms */

    /* ---- UWB 数据新鲜度阈值 ---- */
    g_app_config.uwb_stale_timeout_ms = 500U;        /* 500ms 未更新视为过期 */
    g_app_config.uwb_fault_timeout_ms = 1500U;       /* 1500ms 未更新视为故障 */

    /* ---- 调度与超时类参数 ---- */
    g_app_config.encoder_sample_period_ms = 20U;     /* 编码器 20ms 采样 */
    g_app_config.telemetry_period_ms = 120U;         /* 遥测 120ms 上报 */
    g_app_config.manual_drive_timeout_ms = 500U;     /* 手动驾驶 500ms 超时 */
    g_app_config.arrival_hold_ms = 300U;             /* 到点保持 300ms */
    g_app_config.waypoint_pause_ms = 150U;           /* 航点间暂停 150ms */
    g_app_config.motor_stall_timeout_ms = 1200U;     /* 堵转检测 1200ms */

    /* ---- 到点判定与对准切换阈值 ---- */
    g_app_config.arrival_radius_m = 0.15f;           /* 到点半径 15cm */
    g_app_config.final_accept_radius_m = 0.08f;      /* 最终接受半径 8cm */
    g_app_config.align_enter_deg = 35.0f;            /* 角度>35° 进入对准 */
    g_app_config.align_exit_deg = 15.0f;             /* 角度<15° 退出对准 */
    g_app_config.align_min_correction_deg = 4.0f;    /* 最小修正 4° */
    g_app_config.align_min_angular_rps = 0.25f;      /* 最小对准角速度 */
    g_app_config.heading_slowdown_deg = 20.0f;       /* 航向偏差>20° 减速 */
    g_app_config.target_stop_radius_m = 0.05f;       /* 目标停车半径 5cm */

    /* ---- 接近目标时的速度整形参数 ---- */
    g_app_config.linear_slowdown_far_distance_m = 0.60f;   /* 60cm 处开始远距离减速 */
    g_app_config.linear_slowdown_far_base_mps = 0.08f;     /* 远距离基础速度 0.08m/s */
    g_app_config.linear_slowdown_far_gain = 0.35f;         /* 远距离减速增益 */
    g_app_config.linear_slowdown_near_distance_m = 0.20f;  /* 20cm 处开始近距离减速 */
    g_app_config.linear_slowdown_near_base_mps = 0.03f;    /* 近距离基础速度 0.03m/s */
    g_app_config.linear_slowdown_near_gain = 0.40f;        /* 近距离减速增益 */

    /* ---- 堵转检测阈值 ---- */
    g_app_config.stall_command_steps_s = 200.0f;     /* 指令步频 > 200 步/s 时检测 */
    g_app_config.stall_feedback_steps_s = 40.0f;     /* 反馈 < 40 步/s 视为堵转 */
}

/*
 * 【函数】app_config_get
 * 【功能】获取全局参数的只读指针
 * 【返回】指向全局 AppConfig_t 实例的常量指针
 */
const AppConfig_t *app_config_get(void)
{
    return &g_app_config;
}

/*
 * 【函数】app_config_set_geometry
 * 【功能】运行时修改机械结构参数
 * 【参数】
 *   wheel_radius_mm     — 轮半径（mm），0 表示不修改
 *   track_width_mm      — 轮距（mm），0 表示不修改
 *   encoder_counts_per_rev — 编码器线数，0 表示不修改
 * 【说明】非零保护防止上位机误写 0 值
 */
void app_config_set_geometry(uint16_t wheel_radius_mm, uint16_t track_width_mm, uint16_t encoder_counts_per_rev)
{
    if (wheel_radius_mm != 0U)
    {
        g_app_config.wheel_radius_m = ((float)wheel_radius_mm) / 1000.0f;   /* mm → m */
    }

    if (track_width_mm != 0U)
    {
        g_app_config.track_width_m = ((float)track_width_mm) / 1000.0f;     /* mm → m */
    }

    if (encoder_counts_per_rev != 0U)
    {
        g_app_config.encoder_counts_per_rev = encoder_counts_per_rev;
    }
}

/*
 * 【函数】app_config_set_encoder_reverse
 * 【功能】设置编码器方向反转
 * 【参数】left_reverse / right_reverse — 非负=正向，负值=反向
 */
void app_config_set_encoder_reverse(int8_t left_reverse, int8_t right_reverse)
{
    g_app_config.left_encoder_reverse = (left_reverse >= 0) ? 0 : 1;
    g_app_config.right_encoder_reverse = (right_reverse >= 0) ? 0 : 1;
}

/*
 * 【函数】app_config_set_wheel_speed_pi
 * 【功能】设置轮速 PI 参数（千分值转浮点）
 * 【参数】kp_milli — Kp×1000，ki_milli — Ki×1000
 * 【说明】上位机使用千分值传参避免浮点传输，此处转换为浮点
 */
void app_config_set_wheel_speed_pi(uint16_t kp_milli, uint16_t ki_milli)
{
    g_app_config.wheel_speed_kp = ((float)kp_milli) / 1000.0f;
    g_app_config.wheel_speed_ki = ((float)ki_milli) / 1000.0f;
}

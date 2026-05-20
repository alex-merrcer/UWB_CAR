/*
 * ============================================================================
 * 文件名：navigator.c
 * ============================================================================
 * 【文件功能】导航控制器实现
 * 【在系统中的角色】
 *   根据当前位姿（PoseEstimate）和目标航点（Waypoint），
 *   通过双环 PID 计算线速度和角速度，输出 MotorSetpoint。
 *   被 mission_manager.c 在 DRIVE 状态下调用。
 * 【控制策略详解】
 *   1. 距离环 PID：distance_error → linear_mps（只前进，输出限幅 [0, max]）
 *   2. 航向环 PID：heading_error → angular_rps（输出限幅 [-max, max]）
 *   3. 原地对准模式：航向误差 > align_enter_deg 时，禁止前进只旋转
 *   4. 接近减速：两段线性减速（远距离和近距离）
 *   5. 停车条件：距离 < target_stop_radius_m 时零速输出
 * 【速度整形（两段减速）】
 *   远距离（< 0.6m）：limit = 0.08 + distance × 0.35
 *   近距离（< 0.2m）：limit = 0.03 + distance × 0.40
 *   取两者较小值作为线速度上限
 * 【调用链】
 *   mission_manager → navigator_process() → 计算 MotorSetpoint
 *   stepper.c → stepper_apply_motion() → 执行运动
 * ============================================================================
 */
#include "navigator.h"
#include "app_config.h"
#include "pid_controller.h"

/* ---- 全局状态 ---- */
static PIDController_t g_distance_pid;   /* 距离 PID 控制器 */
static PIDController_t g_heading_pid;    /* 航向 PID 控制器 */
static MotorSetpoint g_setpoint;         /* 运动命令输出 */
static NavigatorStatus g_status;         /* 导航状态 */
static uint32_t g_last_update_ms = 0U;   /* 上次更新时间 */
static uint8_t g_rotating_only = 0U;     /* 原地对准模式标志 */

/*
 * 【函数】navigator_clampf
 * 【功能】浮点数限幅
 */
static float navigator_clampf(float value, float min_value, float max_value)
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
 * 【函数】navigator_absf
 * 【功能】浮点数绝对值
 */
static float navigator_absf(float value)
{
    return (value < 0.0f) ? -value : value;
}

/*
 * 【函数】navigator_normalize_angle_deg
 * 【功能】角度归一化到 [-180°, +180°]
 */
static float navigator_normalize_angle_deg(float angle_deg)
{
    while (angle_deg > 180.0f)
    {
        angle_deg -= 360.0f;
    }
    while (angle_deg < -180.0f)
    {
        angle_deg += 360.0f;
    }
    return angle_deg;
}

/*
 * 【函数】navigator_zero_setpoint
 * 【功能】清零运动命令
 */
static void navigator_zero_setpoint(void)
{
    g_setpoint.linear_mps = 0.0f;
    g_setpoint.angular_rps = 0.0f;
    g_setpoint.left_steps_per_s = 0.0f;
    g_setpoint.right_steps_per_s = 0.0f;
    g_setpoint.enabled = 0U;
}

/*
 * 【函数】navigator_init
 * 【功能】初始化导航控制器
 * 【执行内容】
 *   1. 初始化距离 PID：Kp=0.8, Ki=0.05, Kd=0, 输出限幅 [0, max_linear]
 *   2. 初始化航向 PID：Kp=0.035, Ki=0.001, Kd=0.0005, 输出限幅 [-max_angular, max_angular]
 *   3. 清零运动命令和状态
 */
void navigator_init(void)
{
    const AppConfig_t *config = app_config_get();

    /* 距离 PID：控制前进速度，输出限幅 [0, max_linear]（只前进不后退） */
    pid_init(&g_distance_pid, config->distance_pid_kp, config->distance_pid_ki, config->distance_pid_kd);
    pid_set_limits(&g_distance_pid, 0.0f, config->max_linear_mps);
    pid_set_integral_limits(&g_distance_pid, -0.20f, 0.20f);   /* 积分限幅防饱和 */

    /* 航向 PID：控制角速度，输出限幅 [-max_angular, max_angular] */
    pid_init(&g_heading_pid, config->heading_pid_kp, config->heading_pid_ki, config->heading_pid_kd);
    pid_set_limits(&g_heading_pid, -config->max_angular_rps, config->max_angular_rps);
    pid_set_integral_limits(&g_heading_pid, -0.80f, 0.80f);    /* 积分限幅防饱和 */

    navigator_zero_setpoint();
    g_status.target_heading_deg = 0.0f;
    g_status.heading_error_deg = 0.0f;
    g_status.distance_error_m = 0.0f;
    g_status.rotating_only = 0U;
    g_last_update_ms = 0U;
    g_rotating_only = 0U;
}

/*
 * 【函数】navigator_process
 * 【功能】导航控制主函数（mission_manager 周期调用）
 * 【参数】
 *   now_ms       — 当前系统时间
 *   pose         — 当前位姿估计
 *   target       — 目标航点
 *   target_valid — 目标有效标志
 * 【执行流程】
 *   1. 参数有效性检查（位姿、航向、目标必须都有效）
 *   2. 计算距离误差和目标航向
 *   3. 判断是否需要原地对准
 *   4. 双环 PID 计算线速度和角速度
 *   5. 接近目标时速度整形（两段减速）
 *   6. 原地对准模式处理
 *   7. 非常接近目标时直接停车
 *   8. 输出限幅并存储
 */
void navigator_process(uint32_t now_ms, const PoseEstimate *pose, const Waypoint *target, uint8_t target_valid)
{
    float dt_s;
    float dx_m;
    float dy_m;
    float heading_error_deg;
    float distance_error_m;
    float target_heading_deg;
    float linear_cmd_mps;
    float angular_cmd_rps;
    const AppConfig_t *config = app_config_get();

    /* 参数有效性检查：任一条件不满足则停车 */
    if ((pose == 0) || (target == 0) || !target_valid || !pose->position_valid || !pose->yaw_valid)
    {
        navigator_stop();
        g_last_update_ms = now_ms;
        return;
    }

    /* 计算控制周期（秒） */
    dt_s = (g_last_update_ms == 0U) ? 0.02f : ((float)(now_ms - g_last_update_ms) / 1000.0f);
    if (dt_s <= 0.0f)
    {
        dt_s = 0.02f;
    }

    /* ---- 计算距离误差和目标航向 ---- */
    dx_m = target->x_m - pose->x_m;   /* X 方向偏差 */
    dy_m = target->y_m - pose->y_m;   /* Y 方向偏差 */
    distance_error_m = sqrtf((dx_m * dx_m) + (dy_m * dy_m));   /* 欧氏距离 */
    target_heading_deg = atan2f(dy_m, dx_m) * 57.2957795f;     /* 目标方向角（atan2 返回弧度，×57.3 转度） */
    heading_error_deg = navigator_normalize_angle_deg(target_heading_deg - pose->yaw_deg);   /* 航向误差 */

    /* ---- 原地对准模式判断 ---- */
    /* 航向误差超过进入门限 → 进入原地对准 */
    if (navigator_absf(heading_error_deg) > config->align_enter_deg)
    {
        g_rotating_only = 1U;
    }
    /* 航向误差小于退出门限 → 退出原地对准 */
    else if (g_rotating_only && (navigator_absf(heading_error_deg) < config->align_exit_deg))
    {
        g_rotating_only = 0U;
    }

    /* ---- 双环 PID 计算 ---- */
    linear_cmd_mps = pid_update(&g_distance_pid, distance_error_m, dt_s);   /* 距离环 → 线速度 */
    angular_cmd_rps = pid_update(&g_heading_pid, heading_error_deg, dt_s);  /* 航向环 → 角速度 */

    /* ---- 接近目标时速度整形（两段减速） ---- */
    /* 远距离段（< 0.6m）：线性减速 */
    if (distance_error_m < config->linear_slowdown_far_distance_m)
    {
        float shaped_limit = config->linear_slowdown_far_base_mps + (distance_error_m * config->linear_slowdown_far_gain);
        linear_cmd_mps = (linear_cmd_mps < shaped_limit) ? linear_cmd_mps : shaped_limit;
    }
    /* 近距离段（< 0.2m）：进一步减速 */
    if (distance_error_m < config->linear_slowdown_near_distance_m)
    {
        float shaped_limit = config->linear_slowdown_near_base_mps + (distance_error_m * config->linear_slowdown_near_gain);
        linear_cmd_mps = (linear_cmd_mps < shaped_limit) ? linear_cmd_mps : shaped_limit;
    }

    /* ---- 原地对准模式处理 ---- */
    if (g_rotating_only)
    {
        /* 原地对准时禁止前进，只保留角速度 */
        linear_cmd_mps = 0.0f;
        /* 保证最小角速度，防止 PID 输出太小导致转不动 */
        if ((navigator_absf(heading_error_deg) > config->align_min_correction_deg) &&
            (navigator_absf(angular_cmd_rps) < config->align_min_angular_rps))
        {
            angular_cmd_rps = (heading_error_deg >= 0.0f) ? config->align_min_angular_rps : -config->align_min_angular_rps;
        }
    }
    else if (navigator_absf(heading_error_deg) > config->heading_slowdown_deg)
    {
        /* 非对准模式但航向偏差较大时，压低前进速度 */
        linear_cmd_mps *= config->linear_slowdown_far_gain;
    }

    /* ---- 非常接近目标时直接停车 ---- */
    if (distance_error_m < config->target_stop_radius_m)
    {
        linear_cmd_mps = 0.0f;
        angular_cmd_rps = 0.0f;
    }

    /* ---- 更新状态和输出 ---- */
    g_status.target_heading_deg = target_heading_deg;
    g_status.heading_error_deg = heading_error_deg;
    g_status.distance_error_m = distance_error_m;
    g_status.rotating_only = g_rotating_only;

    /* 输出限幅：线速度 [0, max]（只前进），角速度 [-max, max] */
    g_setpoint.linear_mps = navigator_clampf(linear_cmd_mps, 0.0f, config->max_linear_mps);
    g_setpoint.angular_rps = navigator_clampf(angular_cmd_rps, -config->max_angular_rps, config->max_angular_rps);
    g_setpoint.left_steps_per_s = 0.0f;   /* 由 stepper 差速公式计算 */
    g_setpoint.right_steps_per_s = 0.0f;
    /* 速度足够小时禁用电机 */
    g_setpoint.enabled = (navigator_absf(g_setpoint.linear_mps) > 0.0001f) ||
                         (navigator_absf(g_setpoint.angular_rps) > 0.0001f);

    g_last_update_ms = now_ms;
}

/*
 * 【函数】navigator_stop
 * 【功能】停止导航并重置 PID 状态
 * 【使用场景】任务完成、急停、目标丢失时调用
 */
void navigator_stop(void)
{
    navigator_zero_setpoint();
    pid_reset(&g_distance_pid);
    pid_reset(&g_heading_pid);
    g_status.distance_error_m = 0.0f;
    g_status.heading_error_deg = 0.0f;
    g_status.rotating_only = 0U;
    g_rotating_only = 0U;
}

/*
 * 【函数】navigator_get_setpoint
 * 【功能】获取运动命令的只读指针
 */
const MotorSetpoint *navigator_get_setpoint(void)
{
    return &g_setpoint;
}

/*
 * 【函数】navigator_get_status
 * 【功能】获取导航状态的只读指针
 */
const NavigatorStatus *navigator_get_status(void)
{
    return &g_status;
}

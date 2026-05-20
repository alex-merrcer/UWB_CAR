/*
 * ============================================================================
 * 文件名：pose_estimator.c
 * ============================================================================
 * 【文件功能】位姿估计器实现（UWB + IMU + 编码器融合）
 * 【在系统中的角色】
 *   在主循环中周期调用 pose_estimator_process()，融合三路传感器数据：
 *   - UWB CAN：提供全局位置坐标 (x, y)
 *   - GY95 IMU：提供航向角 (yaw)
 *   - 编码器：提供轮速（用于速度估计和位置插值）
 * 【融合策略】
 *   位置：一阶低通滤波（α=0.35）平滑 UWB 跳点
 *   航向：角度展开 + 一阶低通滤波（α=0.18）消除 ±180° 跳变
 *   速度：从位置变化率计算，一阶低通滤波（α=0.25）
 *   角速度：从航向变化率计算
 * 【跳点抑制】
 *   当 UWB 位置跳变超过 max_jump_m 时拒绝更新，
 *   max_jump_m = pose_jump_base_m + pose_jump_speed_mps × dt
 *   即速度越快允许的跳变越大（高速时 UWB 误差本身也会增大）
 * 【数据有效性保持】
 *   位置和航向在数据源失效后保持有效 pose_hold_valid_ms（600ms），
 *   避免短暂丢数据导致导航立即失能。
 * 【调用链】
 *   main loop → pose_estimator_process()
 *   navigator.c → pose_estimator_get_pose() → 获取位姿用于导航控制
 *   telemetry.c → pose_estimator_get_pose() → 上报位姿
 * ============================================================================
 */
#include "pose_estimator.h"
#include "app_config.h"
#include "sensor_data.h"
#include "uwb_can.h"

/* ---- 全局状态变量 ---- */
static PoseEstimate g_pose;              /* 位姿估计输出 */
static uint32_t g_last_process_ms = 0U;  /* 上次处理时间 */
static uint32_t g_last_position_ms = 0U; /* 上次位置更新时间 */
static uint32_t g_last_yaw_ms = 0U;      /* 上次航向更新时间 */

/* ---- 航向角展开与滤波状态 ---- */
static uint8_t g_yaw_filter_ready = 0U;  /* 航向滤波器就绪标志 */
static float g_last_raw_yaw_deg = 0.0f;  /* 上次原始航向角 */
static float g_yaw_unwrapped_deg = 0.0f; /* 展开后的连续航向角 */
static float g_yaw_filtered_unwrapped_deg = 0.0f; /* 滤波后的连续航向角 */

/*
 * 【函数】pose_normalize_angle_deg
 * 【功能】将角度归一化到 [-180°, +180°] 范围
 * 【参数】angle_deg — 输入角度（度）
 * 【返回】归一化后的角度
 */
static float pose_normalize_angle_deg(float angle_deg)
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
 * 【函数】pose_estimator_init
 * 【功能】初始化位姿估计器
 * 【说明】清零所有状态，包括位姿输出、滤波器状态、时间戳
 */
void pose_estimator_init(void)
{
    /* 位姿输出清零 */
    g_pose.x_m = 0.0f;
    g_pose.y_m = 0.0f;
    g_pose.yaw_deg = 0.0f;
    g_pose.raw_yaw_deg = 0.0f;
    g_pose.speed_mps = 0.0f;
    g_pose.yaw_rate_dps = 0.0f;
    g_pose.position_valid = 0U;
    g_pose.yaw_valid = 0U;
    g_pose.fresh = 0U;
    g_pose.update_time_ms = 0U;

    /* 滤波器状态清零 */
    g_last_process_ms = 0U;
    g_last_position_ms = 0U;
    g_last_yaw_ms = 0U;
    g_yaw_filter_ready = 0U;
    g_last_raw_yaw_deg = 0.0f;
    g_yaw_unwrapped_deg = 0.0f;
    g_yaw_filtered_unwrapped_deg = 0.0f;
}

/*
 * 【函数】pose_estimator_process
 * 【功能】位姿估计主函数（主循环周期调用）
 * 【参数】now_ms — 当前系统时间（毫秒）
 * 【执行流程】
 *   1. 按 pose_update_period_ms 控制调用频率
 *   2. 消费 UWB 数据（优先消费新数据，否则读缓存）
 *   3. 航向角处理：展开 + 低通滤波 + 角速度计算
 *   4. 位置处理：跳点检测 + 低通滤波 + 速度估计
 *   5. 数据有效性管理（超时后标记无效）
 */
void pose_estimator_process(uint32_t now_ms)
{
    uint8_t has_new_pose = 0U;
    UwbPose uwb_pose;
    const AppConfig_t *config = app_config_get();
    const SensorData_t *sensor = sensor_data_get();

    /* 按更新周期控制调用频率 */
    if ((g_last_process_ms != 0U) && ((now_ms - g_last_process_ms) < config->pose_update_period_ms))
    {
        return;
    }

    /* ---- 消费 UWB 数据 ---- */
    has_new_pose = uwb_can_consume_fresh(&uwb_pose);   /* 优先消费新数据 */
    if (!has_new_pose)
    {
        uwb_can_get_pose(&uwb_pose);   /* 无新数据则读取缓存 */
    }

    /* ---- 航向角处理 ---- */
    if (sensor->yaw_valid)
    {
        float raw_yaw_deg = pose_normalize_angle_deg(sensor->yaw_deg);

        if (!g_yaw_filter_ready)
        {
            /* 首次进入：建立滤波初值 */
            g_last_raw_yaw_deg = raw_yaw_deg;
            g_yaw_unwrapped_deg = raw_yaw_deg;
            g_yaw_filtered_unwrapped_deg = raw_yaw_deg;
            g_yaw_filter_ready = 1U;
            g_pose.yaw_rate_dps = 0.0f;
        }
        else
        {
            float dt_s = (g_last_process_ms == 0U) ? 0.02f : ((float)(now_ms - g_last_process_ms) / 1000.0f);
            /* 计算角度增量（已处理 ±180° 跳变） */
            float raw_delta_deg = pose_normalize_angle_deg(raw_yaw_deg - g_last_raw_yaw_deg);
            float previous_filtered_deg = g_pose.yaw_deg;

            /*
             * 角度展开：将 ±180° 范围的角度映射到连续域
             * 例如：179° → 181° 时，增量 = +2°，展开后 = 181°
             * 这样低通滤波不会在 ±180° 边界产生跳变
             */
            g_yaw_unwrapped_deg += raw_delta_deg;

            /* 一阶低通滤波：filtered += α × (raw - filtered) */
            g_yaw_filtered_unwrapped_deg += config->pose_yaw_alpha * (g_yaw_unwrapped_deg - g_yaw_filtered_unwrapped_deg);

            g_last_raw_yaw_deg = raw_yaw_deg;

            /* 计算航向角速度（°/s） */
            if (dt_s > 0.0f)
            {
                g_pose.yaw_rate_dps = pose_normalize_angle_deg(g_yaw_filtered_unwrapped_deg - previous_filtered_deg) / dt_s;
            }
            else
            {
                g_pose.yaw_rate_dps = 0.0f;
            }
        }

        g_pose.raw_yaw_deg = raw_yaw_deg;
        g_pose.yaw_deg = pose_normalize_angle_deg(g_yaw_filtered_unwrapped_deg);   /* 归回 [-180,180] */
        g_pose.yaw_valid = 1U;
        g_last_yaw_ms = now_ms;
    }
    else if ((g_last_yaw_ms == 0U) || ((now_ms - g_last_yaw_ms) > config->pose_hold_valid_ms))
    {
        /* IMU 数据失效且超过保持时间：标记航向无效 */
        g_pose.yaw_valid = 0U;
        g_pose.yaw_rate_dps = 0.0f;
    }

    /* ---- 位置处理 ---- */
    g_pose.fresh = 0U;

    if (has_new_pose && uwb_pose.solve_ok && !uwb_pose.fault && (uwb_can_count_valid_anchors(uwb_pose.valid_mask) >= 3U))
    {
        float previous_x_m = g_pose.x_m;
        float previous_y_m = g_pose.y_m;
        float dt_s = (g_last_position_ms == 0U) ? 0.02f : ((float)(now_ms - g_last_position_ms) / 1000.0f);

        /*
         * 跳点检测门限：
         * max_jump = 基础门限 + 速度 × 时间
         * 速度越快，允许的跳变越大（高速时 UWB 误差本身也会增大）
         */
        float max_jump_m = config->pose_jump_base_m + (config->pose_jump_speed_mps * dt_s);
        float dx_m = uwb_pose.x_m - g_pose.x_m;
        float dy_m = uwb_pose.y_m - g_pose.y_m;
        float jump_m = sqrtf((dx_m * dx_m) + (dy_m * dy_m));

        /* 首次定位或跳变在允许范围内时接受 UWB 数据 */
        if ((!g_pose.position_valid) || (jump_m <= max_jump_m) || (jump_m <= 0.08f))
        {
            if (!g_pose.position_valid)
            {
                /* 首次定位：直接使用 UWB 原始值 */
                g_pose.x_m = uwb_pose.x_m;
                g_pose.y_m = uwb_pose.y_m;
                g_pose.speed_mps = 0.0f;
            }
            else
            {
                float filtered_dx_m;
                float filtered_dy_m;
                float inst_speed_mps;

                /* 一阶低通滤波平滑位置 */
                g_pose.x_m += config->pose_position_alpha * (uwb_pose.x_m - g_pose.x_m);
                g_pose.y_m += config->pose_position_alpha * (uwb_pose.y_m - g_pose.y_m);

                /* 从滤波后的位置变化率计算瞬时速度 */
                filtered_dx_m = g_pose.x_m - previous_x_m;
                filtered_dy_m = g_pose.y_m - previous_y_m;
                inst_speed_mps = sqrtf((filtered_dx_m * filtered_dx_m) + (filtered_dy_m * filtered_dy_m));
                if (dt_s > 0.0f)
                {
                    inst_speed_mps /= dt_s;
                }
                else
                {
                    inst_speed_mps = 0.0f;
                }

                /* 速度低通滤波 */
                g_pose.speed_mps += config->pose_speed_alpha * (inst_speed_mps - g_pose.speed_mps);
            }

            g_pose.position_valid = 1U;
            g_pose.fresh = 1U;   /* 标记有新数据 */
            g_last_position_ms = now_ms;
        }
    }
    else if ((g_last_position_ms == 0U) || ((now_ms - g_last_position_ms) > config->pose_hold_valid_ms) || uwb_pose.fault)
    {
        /* UWB 数据无效且超过保持时间：标记位置无效 */
        g_pose.position_valid = 0U;
        g_pose.speed_mps = 0.0f;
    }

    g_pose.update_time_ms = now_ms;
    g_last_process_ms = now_ms;
}

/*
 * 【函数】pose_estimator_get_pose
 * 【功能】获取位姿估计的只读指针
 * 【返回】指向全局 PoseEstimate 的常量指针
 */
const PoseEstimate *pose_estimator_get_pose(void)
{
    return &g_pose;
}

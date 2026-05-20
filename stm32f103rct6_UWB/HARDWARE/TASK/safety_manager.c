/*
 * ============================================================================
 * 文件名：safety_manager.c
 * ============================================================================
 * 【文件功能】安全保护管理器实现
 * 【在系统中的角色】
 *   在主循环中周期调用 safety_manager_process()，检测各种异常条件，
 *   通过 g_stop_requested 标志通知 main.c 停止运动。
 *   被 main.c 在主循环中调用，结果影响 mission_manager 和 stepper。
 * 【检测项目】
 *   1. UWB 故障/超时：rx_time 超过 uwb_fault_timeout_ms → 故障
 *   2. UWB 不可靠：stale 标志或 rx_time=0 → 停止
 *   3. 解算失败：solve_ok=0 → 停止
 *   4. 基站不足：有效基站 < 3 → 停止
 *   5. 位姿无效：position_valid=0 或 yaw_valid=0 → 停止
 *   6. 编码器故障：encoder_feedback 未就绪 → 停止
 *   7. 电机堵转：指令大但反馈小，持续 motor_stall_timeout_ms → 故障
 *   8. 急停锁定：estop_latched=1 → 停止（需手动清除）
 * 【故障等级】
 *   - 停止（g_stop_requested=1）：暂时停止运动，条件恢复后可继续
 *   - 故障（fault_active=1）：严重故障，需要清除后才能恢复
 * 【调用链】
 *   main loop → safety_manager_process() → 检测异常
 *   main loop → safety_manager_should_stop() → 判断是否停止
 *   stepper.c → stepper_emergency_stop() → 执行紧急停车
 * ============================================================================
 */
#include "safety_manager.h"
#include "app_config.h"
#include "uwb_can.h"

/* ---- 全局状态 ---- */
static SafetyStatus g_safety_status;   /* 安全状态快照 */
static uint8_t g_stop_requested = 0U;  /* 停止请求标志 */
static uint32_t g_stall_start_ms = 0U; /* 堵转检测开始时间 */

/*
 * 【函数】safety_manager_init
 * 【功能】初始化安全保护管理器
 * 【说明】清零所有安全状态标志
 */
void safety_manager_init(void)
{
    g_safety_status.fault_active = 0U;
    g_safety_status.estop_latched = 0U;
    g_safety_status.uwb_timeout = 0U;
    g_safety_status.uwb_unreliable = 0U;
    g_safety_status.insufficient_anchors = 0U;
    g_safety_status.pose_invalid = 0U;
    g_safety_status.solve_invalid = 0U;
    g_safety_status.motor_stall = 0U;
    g_safety_status.encoder_fault = 0U;
    g_stop_requested = 0U;
    g_stall_start_ms = 0U;
}

/*
 * 【函数】safety_manager_process
 * 【功能】安全检查主函数（主循环周期调用）
 * 【参数】
 *   now_ms           — 当前系统时间
 *   uwb_pose         — UWB 定位数据
 *   pose             — 位姿估计
 *   encoder_feedback — 编码器反馈
 *   stepper_status   — 步进电机状态
 *   mission_active   — 任务激活标志
 * 【执行逻辑】
 *   1. 清空瞬态标志（保留 estop_latched）
 *   2. 检测 UWB 相关故障
 *   3. 检测电机堵转
 *   4. 更新安全状态
 */
void safety_manager_process(uint32_t now_ms, const UwbPose *uwb_pose, const PoseEstimate *pose,
                            const EncoderFeedback_t *encoder_feedback, const StepperStatus_t *stepper_status,
                            uint8_t mission_active)
{
    const AppConfig_t *config = app_config_get();
    SafetyStatus next_status = g_safety_status;
    uint8_t valid_anchor_count = 0U;

    /* 每轮先清空除急停锁定以外的瞬态标志 */
    next_status.fault_active = 0U;
    next_status.uwb_timeout = 0U;
    next_status.uwb_unreliable = 0U;
    next_status.insufficient_anchors = 0U;
    next_status.pose_invalid = 0U;
    next_status.solve_invalid = 0U;
    next_status.motor_stall = 0U;
    next_status.encoder_fault = 0U;

    /* 急停锁定时强制请求停止 */
    g_stop_requested = next_status.estop_latched ? 1U : 0U;

    /* ---- UWB 和位姿检查（仅在任务激活时） ---- */
    if (mission_active && (uwb_pose != 0) && (pose != 0))
    {
        valid_anchor_count = uwb_can_count_valid_anchors(uwb_pose->valid_mask);

        /* UWB 故障或超时过久：直接拉起故障 */
        if (uwb_pose->fault ||
            ((uwb_pose->rx_time_ms != 0U) && ((now_ms - uwb_pose->rx_time_ms) > config->uwb_fault_timeout_ms)))
        {
            next_status.uwb_timeout = 1U;
            next_status.fault_active = 1U;   /* 严重故障 */
            g_stop_requested = 1U;
        }
        else
        {
            /* UWB 不可靠：stale 或未收到数据 */
            if (uwb_pose->stale || (uwb_pose->rx_time_ms == 0U))
            {
                next_status.uwb_unreliable = 1U;
                g_stop_requested = 1U;
            }

            /* 解算失败 */
            if (!uwb_pose->solve_ok)
            {
                next_status.solve_invalid = 1U;
                g_stop_requested = 1U;
            }

            /* 有效基站不足（至少需要 3 个才能三边测量） */
            if (valid_anchor_count < 3U)
            {
                next_status.insufficient_anchors = 1U;
                g_stop_requested = 1U;
            }

            /* 位姿无效 */
            if (!pose->position_valid || !pose->yaw_valid)
            {
                next_status.pose_invalid = 1U;
                g_stop_requested = 1U;
            }
        }
    }

    /* ---- 电机堵转检测（仅在任务激活且电机使能时） ---- */
    if (mission_active && (stepper_status != 0) && stepper_status->enabled)
    {
        /* 取指令步频的绝对值 */
        float left_cmd = (stepper_status->left_command_steps_per_s >= 0.0f) ?
                         stepper_status->left_command_steps_per_s : -stepper_status->left_command_steps_per_s;
        float right_cmd = (stepper_status->right_command_steps_per_s >= 0.0f) ?
                          stepper_status->right_command_steps_per_s : -stepper_status->right_command_steps_per_s;

        /* 编码器未就绪：编码器故障 */
        if ((encoder_feedback == 0) || !encoder_feedback->ready)
        {
            next_status.encoder_fault = 1U;
        }
        /* 指令步频超过门限时检测堵转 */
        else if ((left_cmd > config->stall_command_steps_s) || (right_cmd > config->stall_command_steps_s))
        {
            /* 取反馈步频的绝对值 */
            float left_fb = (encoder_feedback->left_steps_per_s >= 0.0f) ?
                            encoder_feedback->left_steps_per_s : -encoder_feedback->left_steps_per_s;
            float right_fb = (encoder_feedback->right_steps_per_s >= 0.0f) ?
                             encoder_feedback->right_steps_per_s : -encoder_feedback->right_steps_per_s;

            /* 命令很大但两轮反馈都很小：疑似卡滞 */
            if ((left_fb < config->stall_feedback_steps_s) && (right_fb < config->stall_feedback_steps_s))
            {
                if (g_stall_start_ms == 0U)
                {
                    g_stall_start_ms = now_ms;   /* 首次检测到，开始计时 */
                }
                else if ((now_ms - g_stall_start_ms) >= config->motor_stall_timeout_ms)
                {
                    /* 持续超时：确认堵转，拉起故障 */
                    next_status.motor_stall = 1U;
                    next_status.fault_active = 1U;
                    g_stop_requested = 1U;
                }
            }
            else
            {
                g_stall_start_ms = 0U;   /* 反馈正常，重置计时 */
            }
        }
        else
        {
            g_stall_start_ms = 0U;   /* 指令不大，重置计时 */
        }
    }
    else
    {
        g_stall_start_ms = 0U;   /* 电机未使能，重置计时 */
    }

    /* 更新安全状态 */
    g_safety_status = next_status;
}

/*
 * 【函数】safety_manager_trigger_estop
 * 【功能】触发急停锁定
 * 【说明】由无线急停命令或遥测急停命令调用，锁定后需手动清除
 */
void safety_manager_trigger_estop(void)
{
    g_safety_status.estop_latched = 1U;
    g_stop_requested = 1U;
}

/*
 * 【函数】safety_manager_clear_estop
 * 【功能】清除急停锁定
 * 【说明】仅清除急停标志，若仍有其他故障则保持停止状态
 */
void safety_manager_clear_estop(void)
{
    g_safety_status.estop_latched = 0U;
    if (!g_safety_status.fault_active)
    {
        g_stop_requested = 0U;   /* 无其他故障时解除停止 */
    }
}

/*
 * 【函数】safety_manager_should_stop
 * 【功能】查询是否应停止运动
 * 【返回】1=应停止，0=可正常运行
 */
uint8_t safety_manager_should_stop(void)
{
    return (g_stop_requested || g_safety_status.fault_active) ? 1U : 0U;
}

/*
 * 【函数】safety_manager_has_fault
 * 【功能】查询是否有严重故障
 * 【返回】1=有故障，0=正常
 */
uint8_t safety_manager_has_fault(void)
{
    return g_safety_status.fault_active;
}

/*
 * 【函数】safety_manager_get_status
 * 【功能】获取安全状态的只读指针
 */
const SafetyStatus *safety_manager_get_status(void)
{
    return &g_safety_status;
}

/*
 * 【函数】safety_manager_get_mask
 * 【功能】将安全状态转换为位掩码（遥测上报用）
 * 【参数】status — SafetyStatus 指针
 * 【返回】uint16_t 位掩码，每位对应一个安全标志
 */
uint16_t safety_manager_get_mask(const SafetyStatus *status)
{
    uint16_t mask = 0U;

    if (status == 0)
    {
        return 0U;
    }

    if (status->fault_active) mask |= SAFETY_FLAG_FAULT_ACTIVE;
    if (status->estop_latched) mask |= SAFETY_FLAG_ESTOP_LATCHED;
    if (status->uwb_timeout) mask |= SAFETY_FLAG_UWB_TIMEOUT;
    if (status->uwb_unreliable) mask |= SAFETY_FLAG_UWB_UNRELIABLE;
    if (status->insufficient_anchors) mask |= SAFETY_FLAG_INSUFFICIENT_ANCHOR;
    if (status->pose_invalid) mask |= SAFETY_FLAG_POSE_INVALID;
    if (status->solve_invalid) mask |= SAFETY_FLAG_SOLVE_INVALID;
    if (status->motor_stall) mask |= SAFETY_FLAG_MOTOR_STALL;
    if (status->encoder_fault) mask |= SAFETY_FLAG_ENCODER_FAULT;

    return mask;
}

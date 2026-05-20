#include "app_phases.h"

#include "encoder_feedback.h"
#include "mission_manager.h"
#include "navigator.h"
#include "pose_estimator.h"
#include "safety_manager.h"
#include "sensor_data.h"
#include "stepper.h"
#include "telemetry.h"
#include "uwb_can.h"
#include "wireless.h"

/*
 * ============================================================================
 * 文件名：app_phases.c
 * ============================================================================
 * 【文件功能】协作式调度各 phase 的具体实现
 * 【整体思路】
 *   本文件把原来混在大循环中的业务逻辑拆成多个顺序执行的阶段，每个阶段只处理
 *   当前最应该做的一件事。这样能让控制链路更清晰，也方便以后单独观察每个阶段
 *   的耗时和行为。
 *
 * 【各阶段职责】
 *   input      ：刷新输入源，包括 UWB、IMU、ADC、编码器、无线命令
 *   estimate   ：根据最新输入更新位姿估计
 *   command    ：处理无线命令和急停命令
 *   decision   ：进行安全判断、任务推进、目标更新
 *   control    ：根据目标和位姿输出运动控制指令
 *   actuator   ：把控制结果交给步进执行层
 *   telemetry  ：整理系统状态并发送遥测
 * ============================================================================
 */

/*
 * 【变量组】phase 层共享上下文
 * 【作用】
 *   这些变量是相邻 phase 之间传递数据的“轻量缓存”，目的是避免把这些中间态
 *   再扩散到更多全局模块中。它们只属于调度层内部，对外不可见。
 */
static UwbPose g_phase_uwb_pose;              /* 当前周期使用的 UWB 快照 */
static Waypoint g_phase_active_target;        /* 当前激活目标点 */
static uint8_t g_phase_target_valid;          /* 当前目标点是否有效 */
static MotorSetpoint g_phase_manual_setpoint; /* 标定模式下的手动运动命令 */
static uint8_t g_phase_manual_active;         /* 当前是否正在执行手动控制 */

/*
 * 【函数】app_phases_init
 * 【功能】初始化 phase 层共享上下文
 * 【说明】
 *   调度器初始化时会先调用这里，把各类中间缓存清零，确保首次运行时不会带着
 *   上一次残留状态进入控制链。
 */
void app_phases_init(void)
{
    g_phase_uwb_pose.x_m = 0.0f;
    g_phase_uwb_pose.y_m = 0.0f;
    g_phase_uwb_pose.valid_mask = 0U;
    g_phase_uwb_pose.solve_ok = 0U;
    g_phase_uwb_pose.rx_time_ms = 0U;
    g_phase_uwb_pose.fresh = 0U;
    g_phase_uwb_pose.stale = 1U;
    g_phase_uwb_pose.fault = 0U;

    g_phase_active_target.x_m = 0.0f;
    g_phase_active_target.y_m = 0.0f;
    g_phase_target_valid = 0U;

    g_phase_manual_setpoint.linear_mps = 0.0f;
    g_phase_manual_setpoint.angular_rps = 0.0f;
    g_phase_manual_setpoint.left_steps_per_s = 0.0f;
    g_phase_manual_setpoint.right_steps_per_s = 0.0f;
    g_phase_manual_setpoint.enabled = 0U;
    g_phase_manual_active = 0U;
}

/*
 * 【函数】app_phase_input
 * 【功能】输入采集阶段
 * 【内容】
 *   - 更新 UWB CAN 数据的新鲜度与故障状态
 *   - 刷新 IMU/ADC 传感器快照
 *   - 刷新编码器反馈
 *   - 解析无线串口缓存，形成待处理命令
 */
void app_phase_input(uint32_t now_ms)
{
    uwb_can_process(now_ms);
    sensor_process(now_ms);
    encoder_feedback_process(now_ms);
    wireless_process(now_ms);
}

/*
 * 【函数】app_phase_estimate
 * 【功能】状态估计阶段
 * 【说明】
 *   位姿估计器会融合 UWB 位置、GY95 航向和编码器速度信息，得到后续导航控制
 *   统一使用的 PoseEstimate 快照。
 */
void app_phase_estimate(uint32_t now_ms)
{
    pose_estimator_process(now_ms);
}

/*
 * 【函数】app_phase_command
 * 【功能】命令处理阶段
 * 【说明】
 *   这一阶段只处理“外部意图”，即无线模块下发的目标点、路线和急停命令。
 *   命令从无线缓冲区中不断取出，直到本轮已经没有待处理命令。
 *
 * 【特殊处理】
 *   - 急停命令优先级最高：立即触发安全急停、停止导航、执行电机急停。
 *   - 标定模式下不接受正常任务命令，避免调试阶段误推进自动任务。
 */
void app_phase_command(uint32_t now_ms)
{
    NavCommand command;

    (void)now_ms;

    while (wireless_fetch_command(&command))
    {
        if (command.type == NAV_CMD_EMERGENCY_STOP)
        {
            safety_manager_trigger_estop();
            mission_manager_apply_command(&command);
            navigator_stop();
            stepper_emergency_stop();
        }
        else if (!telemetry_is_calibration_mode())
        {
            /* 接收到正常任务命令时，先解除之前的软件急停锁定，再交给任务管理器。 */
            safety_manager_clear_estop();
            mission_manager_apply_command(&command);
        }
    }
}

/*
 * 【函数】app_phase_decision
 * 【功能】决策阶段
 * 【内容】
 *   1. 获取最新 UWB、位姿、编码器、步进状态快照。
 *   2. 运行安全管理器，判断当前是否应该停机或报码。
 *   3. 推进任务状态机，决定当前有没有有效目标点。
 *
 * 【为什么把安全检查放在这里】
 *   因为它依赖输入层和估计层的最新结果，同时又会影响后面的控制和执行阶段，
 *   放在 decision phase 最合适。
 */
void app_phase_decision(uint32_t now_ms)
{
    const PoseEstimate *pose = pose_estimator_get_pose();
    const EncoderFeedback_t *encoder_feedback = encoder_feedback_get();
    const StepperStatus_t *stepper_status = stepper_get_status();
    const uint8_t calibration_mode = telemetry_is_calibration_mode();
    const uint8_t route_active = mission_manager_has_active_route();

    uwb_can_get_pose(&g_phase_uwb_pose);

    safety_manager_process(
        now_ms,
        &g_phase_uwb_pose,
        pose,
        encoder_feedback,
        stepper_status,
        (uint8_t)(route_active && !calibration_mode));

    mission_manager_process(
        now_ms,
        pose,
        (uint8_t)(safety_manager_should_stop() || calibration_mode),
        safety_manager_has_fault());

    /* 记录本轮任务管理器给出的有效目标，供 control/telemetry phase 使用。 */
    g_phase_target_valid = mission_manager_get_active_target(&g_phase_active_target);
}

/*
 * 【函数】app_phase_control
 * 【功能】控制阶段
 * 【控制优先级】
 *   1. 手动控制优先于自动导航；
 *   2. 标定模式下不推进自动导航；
 *   3. 只有存在有效目标且安全状态允许时，才执行导航控制；
 *   4. 其他情况统一让 navigator 进入 stop 状态。
 */
void app_phase_control(uint32_t now_ms)
{
    const PoseEstimate *pose = pose_estimator_get_pose();
    const NavigatorStatus *navigator_status;

    /* 先检查是否有来自遥测模块的手动接管命令。 */
    g_phase_manual_active = telemetry_get_manual_override(now_ms, &g_phase_manual_setpoint);

    if (g_phase_manual_active != 0U)
    {
        navigator_stop();
        return;
    }

    if (telemetry_is_calibration_mode())
    {
        navigator_stop();
        return;
    }

    if ((g_phase_target_valid != 0U) && !safety_manager_should_stop())
    {
        navigator_process(now_ms, pose, &g_phase_active_target, 1U);
    }
    else
    {
        navigator_stop();
    }

    /* 把导航器当前是否处于“纯转向模式”同步给任务管理器。 */
    navigator_status = navigator_get_status();
    mission_manager_update_nav_mode(navigator_status->rotating_only);
}

/*
 * 【函数】app_phase_actuator
 * 【功能】执行阶段
 * 【内容】
 *   根据上一阶段形成的控制结果，决定最终要下发给步进执行层的命令。
 *
 * 【执行优先级】
 *   手动控制 > 标定模式停机 > 安全停机 > 自动导航输出
 *
 * 【注意】
 *   最后一定会调用 stepper_process()，因为轮速闭环和步进状态刷新需要持续进行。
 */
void app_phase_actuator(uint32_t now_ms)
{
    MotorSetpoint stop_command;
    const MotorSetpoint *setpoint;
    const EncoderFeedback_t *encoder_feedback = encoder_feedback_get();

    if (g_phase_manual_active != 0U)
    {
        stepper_apply_motion(&g_phase_manual_setpoint);
    }
    else if (telemetry_is_calibration_mode())
    {
        stepper_stop();
    }
    else if (safety_manager_should_stop())
    {
        /* 安全停机时显式下发零速度命令，避免残留运动指令继续生效。 */
        stop_command.linear_mps = 0.0f;
        stop_command.angular_rps = 0.0f;
        stop_command.left_steps_per_s = 0.0f;
        stop_command.right_steps_per_s = 0.0f;
        stop_command.enabled = 0U;
        stepper_apply_motion(&stop_command);
    }
    else
    {
        setpoint = navigator_get_setpoint();
        stepper_apply_motion(setpoint);
    }

    stepper_process(now_ms, encoder_feedback);
}

/*
 * 【函数】app_phase_telemetry
 * 【功能】遥测阶段
 * 【说明】
 *   本阶段把当前周期已经确定下来的各类系统状态组装成一个 TelemetrySnapshot，
 *   再交给 telemetry 模块统一编码和发送。这样遥测层不需要自己四处查模块状态，
 *   结构更清晰，也便于控制“这一帧反映的是同一轮控制周期的状态”。
 */
void app_phase_telemetry(uint32_t now_ms)
{
    TelemetrySnapshot_t snapshot;

    snapshot.pose = pose_estimator_get_pose();
    snapshot.uwb_pose = &g_phase_uwb_pose;
    snapshot.route = mission_manager_get_route();
    snapshot.safety_status = safety_manager_get_status();
    snapshot.navigator_status = navigator_get_status();
    snapshot.encoder_feedback = encoder_feedback_get();
    snapshot.nav_state = mission_manager_get_state();
    snapshot.target_valid = g_phase_target_valid;
    snapshot.active_target = g_phase_active_target;

    telemetry_process(now_ms, &snapshot);
}

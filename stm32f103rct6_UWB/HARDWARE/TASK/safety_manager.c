#include "safety_manager.h"

#include "app_config.h"
#include "uwb_can.h"

#define SAFETY_TIMEOUT_FAULT_MS       1500U

static SafetyStatus g_safety_status;
static uint8_t g_stop_requested = 0U;
static uint32_t g_stall_start_ms = 0U;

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

void safety_manager_process(uint32_t now_ms, const UwbPose *uwb_pose, const PoseEstimate *pose,
                            const EncoderFeedback_t *encoder_feedback, const StepperStatus_t *stepper_status,
                            uint8_t mission_active)
{
    const AppConfig_t *config = app_config_get();
    SafetyStatus next_status = g_safety_status;
    uint8_t valid_anchor_count = 0U;

    next_status.fault_active = 0U;
    next_status.uwb_timeout = 0U;
    next_status.uwb_unreliable = 0U;
    next_status.insufficient_anchors = 0U;
    next_status.pose_invalid = 0U;
    next_status.solve_invalid = 0U;
    next_status.motor_stall = 0U;
    next_status.encoder_fault = 0U;

    g_stop_requested = next_status.estop_latched ? 1U : 0U;

    if (mission_active && (uwb_pose != 0) && (pose != 0))
    {
        valid_anchor_count = uwb_can_count_valid_anchors(uwb_pose->valid_mask);

        if (uwb_pose->fault ||
            ((uwb_pose->rx_time_ms != 0U) && ((now_ms - uwb_pose->rx_time_ms) > SAFETY_TIMEOUT_FAULT_MS)))
        {
            next_status.uwb_timeout = 1U;
            next_status.fault_active = 1U;
            g_stop_requested = 1U;
        }
        else
        {
            if (uwb_pose->stale || (uwb_pose->rx_time_ms == 0U))
            {
                next_status.uwb_unreliable = 1U;
                g_stop_requested = 1U;
            }

            if (!uwb_pose->solve_ok)
            {
                next_status.solve_invalid = 1U;
                g_stop_requested = 1U;
            }

            if (valid_anchor_count < 3U)
            {
                next_status.insufficient_anchors = 1U;
                g_stop_requested = 1U;
            }

            if (!pose->position_valid || !pose->yaw_valid)
            {
                next_status.pose_invalid = 1U;
                g_stop_requested = 1U;
            }
        }
    }

    if (mission_active && (stepper_status != 0) && stepper_status->enabled)
    {
        float left_cmd = (stepper_status->left_command_steps_per_s >= 0.0f) ?
                         stepper_status->left_command_steps_per_s : -stepper_status->left_command_steps_per_s;
        float right_cmd = (stepper_status->right_command_steps_per_s >= 0.0f) ?
                          stepper_status->right_command_steps_per_s : -stepper_status->right_command_steps_per_s;

        if ((encoder_feedback == 0) || !encoder_feedback->ready)
        {
            next_status.encoder_fault = 1U;
        }
        else if ((left_cmd > config->stall_command_steps_s) || (right_cmd > config->stall_command_steps_s))
        {
            float left_fb = (encoder_feedback->left_steps_per_s >= 0.0f) ?
                            encoder_feedback->left_steps_per_s : -encoder_feedback->left_steps_per_s;
            float right_fb = (encoder_feedback->right_steps_per_s >= 0.0f) ?
                             encoder_feedback->right_steps_per_s : -encoder_feedback->right_steps_per_s;

            if ((left_fb < config->stall_feedback_steps_s) && (right_fb < config->stall_feedback_steps_s))
            {
                if (g_stall_start_ms == 0U)
                {
                    g_stall_start_ms = now_ms;
                }
                else if ((now_ms - g_stall_start_ms) >= config->motor_stall_timeout_ms)
                {
                    next_status.motor_stall = 1U;
                    next_status.fault_active = 1U;
                    g_stop_requested = 1U;
                }
            }
            else
            {
                g_stall_start_ms = 0U;
            }
        }
        else
        {
            g_stall_start_ms = 0U;
        }
    }
    else
    {
        g_stall_start_ms = 0U;
    }

    g_safety_status = next_status;
}

void safety_manager_trigger_estop(void)
{
    g_safety_status.estop_latched = 1U;
    g_stop_requested = 1U;
}

void safety_manager_clear_estop(void)
{
    g_safety_status.estop_latched = 0U;
    if (!g_safety_status.fault_active)
    {
        g_stop_requested = 0U;
    }
}

uint8_t safety_manager_should_stop(void)
{
    return (g_stop_requested || g_safety_status.fault_active) ? 1U : 0U;
}

uint8_t safety_manager_has_fault(void)
{
    return g_safety_status.fault_active;
}

const SafetyStatus *safety_manager_get_status(void)
{
    return &g_safety_status;
}

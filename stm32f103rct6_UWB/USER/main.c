#include "adc.h"
#include "board.h"
#include "can.h"
#include "delay.h"
#include "encoder_feedback.h"
#include "gy95.h"
#include "app_config.h"
#include "mission_manager.h"
#include "navigator.h"
#include "pose_estimator.h"
#include "safety_manager.h"
#include "sensor_data.h"
#include "stepper.h"
#include "sys.h"
#include "telemetry.h"
#include "usart2.h"
#include "uwb_can.h"
#include "wireless.h"

int main(void)
{
    NavCommand command;
    Waypoint target;
    UwbPose uwb_pose;
    const PoseEstimate *pose;
    const MotorSetpoint *setpoint;
    const NavigatorStatus *navigator_status;
    const MissionRoute *route;
    const SafetyStatus *safety_status;
    const EncoderFeedback_t *encoder_feedback;
    const StepperStatus_t *stepper_status;
    TelemetrySnapshot_t telemetry_snapshot;
    MotorSetpoint manual_override;

    SystemCoreClockUpdate();
    delay_init();
    NVIC_PriorityGroupConfig(NVIC_PriorityGroup_4);

    app_config_init();
    Adc_Init();
    I2C_GY95_GPIO_Config();
    Gy_Init();
    usart2_init(115200);
    uart4_init(115200);
    board_init();

    uwb_can_init();
    wireless_init();
    sensor_data_init();
    pose_estimator_init();
    telemetry_init();
    encoder_feedback_init();
    mission_manager_init();
    navigator_init();
    safety_manager_init();
    stepper_init();
    stepper_enable();

    while (1)
    {
        uint32_t now_ms = millis();

        uwb_can_process(now_ms);
        sensor_process(now_ms);
        pose_estimator_process(now_ms);
        encoder_feedback_process(now_ms);
        wireless_process(now_ms);

        while (wireless_fetch_command(&command))
        {
            if (command.type == NAV_CMD_EMERGENCY_STOP)
            {
                safety_manager_trigger_estop();
                mission_manager_apply_command(&command);
                navigator_stop();
                stepper_emergency_stop();
            }
            else
            {
                if (!telemetry_is_calibration_mode())
                {
                    safety_manager_clear_estop();
                    mission_manager_apply_command(&command);
                }
            }
        }

        pose = pose_estimator_get_pose();
        uwb_can_get_pose(&uwb_pose);
        encoder_feedback = encoder_feedback_get();
        stepper_status = stepper_get_status();
        safety_manager_process(now_ms, &uwb_pose, pose, encoder_feedback, stepper_status,
                               mission_manager_has_active_route() && !telemetry_is_calibration_mode());
        mission_manager_process(now_ms, pose,
                                (uint8_t)(safety_manager_should_stop() || telemetry_is_calibration_mode()),
                                safety_manager_has_fault());

        if (telemetry_get_manual_override(now_ms, &manual_override))
        {
            navigator_stop();
            stepper_apply_motion(&manual_override);
        }
        else if (telemetry_is_calibration_mode())
        {
            navigator_stop();
            stepper_stop();
        }
        else if (mission_manager_get_active_target(&target) && !safety_manager_should_stop())
        {
            navigator_process(now_ms, pose, &target, 1U);
        }
        else
        {
            navigator_stop();
        }

        navigator_status = navigator_get_status();
        mission_manager_update_nav_mode(navigator_status->rotating_only);
        setpoint = navigator_get_setpoint();

        if (safety_manager_should_stop())
        {
            MotorSetpoint stop_command;

            stop_command.linear_mps = 0.0f;
            stop_command.angular_rps = 0.0f;
            stop_command.left_steps_per_s = 0.0f;
            stop_command.right_steps_per_s = 0.0f;
            stop_command.enabled = 0U;
            stepper_apply_motion(&stop_command);
        }
        else
        {
            if (!telemetry_is_calibration_mode())
            {
                stepper_apply_motion(setpoint);
            }
        }

        stepper_process(now_ms, encoder_feedback);

        route = mission_manager_get_route();
        safety_status = safety_manager_get_status();
        telemetry_snapshot.pose = pose;
        telemetry_snapshot.uwb_pose = &uwb_pose;
        telemetry_snapshot.route = route;
        telemetry_snapshot.safety_status = safety_status;
        telemetry_snapshot.navigator_status = navigator_status;
        telemetry_snapshot.encoder_feedback = encoder_feedback;
        telemetry_snapshot.nav_state = mission_manager_get_state();
        telemetry_snapshot.target_valid = mission_manager_get_active_target(&telemetry_snapshot.active_target);
        telemetry_process(now_ms, &telemetry_snapshot);
    }
}

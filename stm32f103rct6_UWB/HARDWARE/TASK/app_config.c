#include "app_config.h"

static AppConfig_t g_app_config;

void app_config_init(void)
{
    g_app_config.wheel_radius_m = 0.034f;
    g_app_config.track_width_m = 0.20f;
    g_app_config.steps_per_rev = 200.0f;
    g_app_config.microsteps = 16.0f;
    g_app_config.encoder_counts_per_rev = 1024U;
    g_app_config.left_encoder_reverse = 0;
    g_app_config.right_encoder_reverse = 0;
    g_app_config.left_motor_reverse = 0;
    g_app_config.right_motor_reverse = 0;
    g_app_config.max_linear_mps = 0.35f;
    g_app_config.max_angular_rps = 2.20f;
    g_app_config.max_wheel_linear_mps = 0.45f;
    g_app_config.stepper_accel_steps_s2 = 4800.0f;
    g_app_config.distance_pid_kp = 0.80f;
    g_app_config.distance_pid_ki = 0.05f;
    g_app_config.distance_pid_kd = 0.0f;
    g_app_config.heading_pid_kp = 0.035f;
    g_app_config.heading_pid_ki = 0.0010f;
    g_app_config.heading_pid_kd = 0.0005f;
    g_app_config.wheel_speed_kp = 0.18f;
    g_app_config.wheel_speed_ki = 0.40f;
    g_app_config.wheel_speed_integral_limit = 1800.0f;
    g_app_config.wheel_feedback_alpha = 0.35f;
    g_app_config.encoder_sample_period_ms = 20U;
    g_app_config.telemetry_period_ms = 120U;
    g_app_config.manual_drive_timeout_ms = 500U;
    g_app_config.arrival_hold_ms = 300U;
    g_app_config.waypoint_pause_ms = 150U;
    g_app_config.motor_stall_timeout_ms = 1200U;
    g_app_config.arrival_radius_m = 0.15f;
    g_app_config.final_accept_radius_m = 0.08f;
    g_app_config.align_enter_deg = 35.0f;
    g_app_config.align_exit_deg = 15.0f;
    g_app_config.stall_command_steps_s = 200.0f;
    g_app_config.stall_feedback_steps_s = 40.0f;
}

const AppConfig_t *app_config_get(void)
{
    return &g_app_config;
}

void app_config_set_geometry(uint16_t wheel_radius_mm, uint16_t track_width_mm, uint16_t encoder_counts_per_rev)
{
    if (wheel_radius_mm != 0U)
    {
        g_app_config.wheel_radius_m = ((float)wheel_radius_mm) / 1000.0f;
    }

    if (track_width_mm != 0U)
    {
        g_app_config.track_width_m = ((float)track_width_mm) / 1000.0f;
    }

    if (encoder_counts_per_rev != 0U)
    {
        g_app_config.encoder_counts_per_rev = encoder_counts_per_rev;
    }
}

void app_config_set_encoder_reverse(int8_t left_reverse, int8_t right_reverse)
{
    g_app_config.left_encoder_reverse = (left_reverse >= 0) ? 0 : 1;
    g_app_config.right_encoder_reverse = (right_reverse >= 0) ? 0 : 1;
}

void app_config_set_wheel_speed_pi(uint16_t kp_milli, uint16_t ki_milli)
{
    g_app_config.wheel_speed_kp = ((float)kp_milli) / 1000.0f;
    g_app_config.wheel_speed_ki = ((float)ki_milli) / 1000.0f;
}

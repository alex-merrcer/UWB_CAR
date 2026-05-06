#ifndef __APP_CONFIG_H
#define __APP_CONFIG_H

#include "sys.h"

typedef struct
{
    float wheel_radius_m;
    float track_width_m;
    float steps_per_rev;
    float microsteps;
    uint16_t encoder_counts_per_rev;
    int8_t left_encoder_reverse;
    int8_t right_encoder_reverse;
    int8_t left_motor_reverse;
    int8_t right_motor_reverse;
    float max_linear_mps;
    float max_angular_rps;
    float max_wheel_linear_mps;
    float stepper_accel_steps_s2;
    float distance_pid_kp;
    float distance_pid_ki;
    float distance_pid_kd;
    float heading_pid_kp;
    float heading_pid_ki;
    float heading_pid_kd;
    float wheel_speed_kp;
    float wheel_speed_ki;
    float wheel_speed_integral_limit;
    float wheel_feedback_alpha;
    uint16_t encoder_sample_period_ms;
    uint16_t telemetry_period_ms;
    uint16_t manual_drive_timeout_ms;
    uint16_t arrival_hold_ms;
    uint16_t waypoint_pause_ms;
    uint16_t motor_stall_timeout_ms;
    float arrival_radius_m;
    float final_accept_radius_m;
    float align_enter_deg;
    float align_exit_deg;
    float stall_command_steps_s;
    float stall_feedback_steps_s;
} AppConfig_t;

void app_config_init(void);
const AppConfig_t *app_config_get(void);
void app_config_set_geometry(uint16_t wheel_radius_mm, uint16_t track_width_mm, uint16_t encoder_counts_per_rev);
void app_config_set_encoder_reverse(int8_t left_reverse, int8_t right_reverse);
void app_config_set_wheel_speed_pi(uint16_t kp_milli, uint16_t ki_milli);

#endif

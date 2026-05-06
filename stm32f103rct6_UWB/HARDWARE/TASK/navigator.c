#include "navigator.h"

#include "app_config.h"
#include "pid_controller.h"

static PIDController_t g_distance_pid;
static PIDController_t g_heading_pid;
static MotorSetpoint g_setpoint;
static NavigatorStatus g_status;
static uint32_t g_last_update_ms = 0U;
static uint8_t g_rotating_only = 0U;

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

static float navigator_absf(float value)
{
    return (value < 0.0f) ? -value : value;
}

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

static void navigator_zero_setpoint(void)
{
    g_setpoint.linear_mps = 0.0f;
    g_setpoint.angular_rps = 0.0f;
    g_setpoint.left_steps_per_s = 0.0f;
    g_setpoint.right_steps_per_s = 0.0f;
    g_setpoint.enabled = 0U;
}

void navigator_init(void)
{
    const AppConfig_t *config = app_config_get();

    pid_init(&g_distance_pid, config->distance_pid_kp, config->distance_pid_ki, config->distance_pid_kd);
    pid_set_limits(&g_distance_pid, 0.0f, config->max_linear_mps);
    pid_set_integral_limits(&g_distance_pid, -0.20f, 0.20f);

    pid_init(&g_heading_pid, config->heading_pid_kp, config->heading_pid_ki, config->heading_pid_kd);
    pid_set_limits(&g_heading_pid, -config->max_angular_rps, config->max_angular_rps);
    pid_set_integral_limits(&g_heading_pid, -0.80f, 0.80f);

    navigator_zero_setpoint();
    g_status.target_heading_deg = 0.0f;
    g_status.heading_error_deg = 0.0f;
    g_status.distance_error_m = 0.0f;
    g_status.rotating_only = 0U;
    g_last_update_ms = 0U;
    g_rotating_only = 0U;
}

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

    if ((pose == 0) || (target == 0) || !target_valid || !pose->position_valid || !pose->yaw_valid)
    {
        navigator_stop();
        g_last_update_ms = now_ms;
        return;
    }

    dt_s = (g_last_update_ms == 0U) ? 0.02f : ((float)(now_ms - g_last_update_ms) / 1000.0f);
    if (dt_s <= 0.0f)
    {
        dt_s = 0.02f;
    }

    dx_m = target->x_m - pose->x_m;
    dy_m = target->y_m - pose->y_m;
    distance_error_m = sqrtf((dx_m * dx_m) + (dy_m * dy_m));
    target_heading_deg = atan2f(dy_m, dx_m) * 57.2957795f;
    heading_error_deg = navigator_normalize_angle_deg(target_heading_deg - pose->yaw_deg);

    if (navigator_absf(heading_error_deg) > config->align_enter_deg)
    {
        g_rotating_only = 1U;
    }
    else if (g_rotating_only && (navigator_absf(heading_error_deg) < config->align_exit_deg))
    {
        g_rotating_only = 0U;
    }

    linear_cmd_mps = pid_update(&g_distance_pid, distance_error_m, dt_s);
    angular_cmd_rps = pid_update(&g_heading_pid, heading_error_deg, dt_s);

    if (distance_error_m < 0.60f)
    {
        linear_cmd_mps = (linear_cmd_mps < (0.08f + (distance_error_m * 0.35f))) ?
                         linear_cmd_mps : (0.08f + (distance_error_m * 0.35f));
    }
    if (distance_error_m < 0.20f)
    {
        linear_cmd_mps = (linear_cmd_mps < (0.03f + (distance_error_m * 0.40f))) ?
                         linear_cmd_mps : (0.03f + (distance_error_m * 0.40f));
    }

    if (g_rotating_only)
    {
        linear_cmd_mps = 0.0f;
        if ((navigator_absf(heading_error_deg) > 4.0f) && (navigator_absf(angular_cmd_rps) < 0.25f))
        {
            angular_cmd_rps = (heading_error_deg >= 0.0f) ? 0.25f : -0.25f;
        }
    }
    else if (navigator_absf(heading_error_deg) > 20.0f)
    {
        linear_cmd_mps *= 0.35f;
    }

    if (distance_error_m < 0.05f)
    {
        linear_cmd_mps = 0.0f;
        angular_cmd_rps = 0.0f;
    }

    g_status.target_heading_deg = target_heading_deg;
    g_status.heading_error_deg = heading_error_deg;
    g_status.distance_error_m = distance_error_m;
    g_status.rotating_only = g_rotating_only;

    g_setpoint.linear_mps = navigator_clampf(linear_cmd_mps, 0.0f, config->max_linear_mps);
    g_setpoint.angular_rps = navigator_clampf(angular_cmd_rps, -config->max_angular_rps, config->max_angular_rps);
    g_setpoint.left_steps_per_s = 0.0f;
    g_setpoint.right_steps_per_s = 0.0f;
    g_setpoint.enabled = (navigator_absf(g_setpoint.linear_mps) > 0.0001f) ||
                         (navigator_absf(g_setpoint.angular_rps) > 0.0001f);

    g_last_update_ms = now_ms;
}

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

const MotorSetpoint *navigator_get_setpoint(void)
{
    return &g_setpoint;
}

const NavigatorStatus *navigator_get_status(void)
{
    return &g_status;
}

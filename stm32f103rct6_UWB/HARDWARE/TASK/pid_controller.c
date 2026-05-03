#include "pid_controller.h"
#include "sensor_data.h"
#include "uwb_driver.h"
#include "kalman_filter.h"
#include "stepper.h"
#include "delay.h"
#include "math.h"

/* Global motion command */
MotionCommand_t g_motion_cmd;

/* Global PID controller instance (heading) */
static PIDController_t g_heading_pid;

void pid_init(PIDController_t *pid, float Kp, float Ki, float Kd)
{
    pid->Kp = Kp;
    pid->Ki = Ki;
    pid->Kd = Kd;

    pid->setpoint = 0.0f;
    pid->process_value = 0.0f;
    pid->error = 0.0f;
    pid->last_error = 0.0f;
    pid->integral = 0.0f;
    pid->derivative = 0.0f;
    pid->output = 0.0f;

    pid->output_min = -1.0f;
    pid->output_max = 1.0f;
    pid->integral_min = -10.0f;
    pid->integral_max = 10.0f;

    pid->enabled = 1;
    pid->last_time = millis();
    pid->dt = 0.01f;
}

void pid_set_limits(PIDController_t *pid, float output_min, float output_max)
{
    pid->output_min = output_min;
    pid->output_max = output_max;
}

void pid_set_integral_limits(PIDController_t *pid, float integral_min, float integral_max)
{
    pid->integral_min = integral_min;
    pid->integral_max = integral_max;
}

void pid_set_setpoint(PIDController_t *pid, float setpoint)
{
    pid->setpoint = setpoint;
}

float pid_calculate(PIDController_t *pid, float process_value)
{
    if (!pid->enabled) {
        return 0.0f;
    }

    /* Calculate dt */
    uint32_t current_time = millis();
    pid->dt = (current_time - pid->last_time) / 1000.0f;
    if (pid->dt <= 0.0f) {
        pid->dt = 0.01f;
    }
    pid->last_time = current_time;

    /* Update process value */
    pid->process_value = process_value;

    /* Calculate error */
    pid->error = pid->setpoint - process_value;

    /* Calculate integral */
    pid->integral += pid->error * pid->dt;

    /* Integral clamping */
    if (pid->integral > pid->integral_max) {
        pid->integral = pid->integral_max;
    } else if (pid->integral < pid->integral_min) {
        pid->integral = pid->integral_min;
    }

    /* Calculate derivative */
    pid->derivative = (pid->error - pid->last_error) / pid->dt;
    pid->last_error = pid->error;

    /* Calculate PID output */
    pid->output = pid->Kp * pid->error +
                  pid->Ki * pid->integral +
                  pid->Kd * pid->derivative;

    /* Output clamping */
    if (pid->output > pid->output_max) {
        pid->output = pid->output_max;
    } else if (pid->output < pid->output_min) {
        pid->output = pid->output_min;
    }

    return pid->output;
}

void pid_reset(PIDController_t *pid)
{
    pid->error = 0.0f;
    pid->last_error = 0.0f;
    pid->integral = 0.0f;
    pid->derivative = 0.0f;
    pid->output = 0.0f;
    pid->last_time = millis();
}

void pid_enable(PIDController_t *pid, uint8_t enable)
{
    pid->enabled = enable;
    if (!enable) {
        pid_reset(pid);
    }
}

void motion_control_init(void)
{
    g_motion_cmd.linear_velocity = 0.0f;
    g_motion_cmd.angular_velocity = 0.0f;
    g_motion_cmd.target_x = 0.0f;
    g_motion_cmd.target_y = 0.0f;
    g_motion_cmd.valid = 0;

    pid_init(&g_heading_pid, 0.05f, 0.001f, 0.005f);
    pid_set_limits(&g_heading_pid, -1.0f, 1.0f);
    pid_set_integral_limits(&g_heading_pid, -10.0f, 10.0f);
}

void motion_control_update(float current_x, float current_y, float current_yaw)
{
    if (!g_motion_cmd.valid) {
        return;
    }

    float error_x = g_motion_cmd.target_x - current_x;
    float error_y = g_motion_cmd.target_y - current_y;

    float distance_error = sqrtf(error_x * error_x + error_y * error_y);

    float target_heading_rad = atan2f(error_y, error_x);
    float target_heading = target_heading_rad * 180.0f / 3.14159f;
    float heading_error = target_heading - current_yaw;

    /* Normalize to [-180, 180] */
    while (heading_error > 180.0f) heading_error -= 360.0f;
    while (heading_error < -180.0f) heading_error += 360.0f;

    pid_set_setpoint(&g_heading_pid, target_heading);
    float pid_output_yaw = pid_calculate(&g_heading_pid, current_yaw);

    if (distance_error > 0.1f) {
        if (fabsf(heading_error) > 10.0f) {
            g_motion_cmd.linear_velocity = 0.0f;
            g_motion_cmd.angular_velocity = pid_output_yaw;
        } else {
            g_motion_cmd.linear_velocity = 0.2f;
            g_motion_cmd.angular_velocity = pid_output_yaw;
        }
    } else {
        g_motion_cmd.linear_velocity = 0.0f;
        g_motion_cmd.angular_velocity = pid_output_yaw;

        if (distance_error < 0.05f) {
            g_motion_cmd.linear_velocity = 0.0f;
            g_motion_cmd.angular_velocity = 0.0f;
            g_motion_cmd.valid = 0;
        }
    }
}

void motion_control_set_target(float x, float y)
{
    g_motion_cmd.target_x = x;
    g_motion_cmd.target_y = y;
    g_motion_cmd.valid = 1;
}

/* Navigation process — called from main loop */
void nav_process(void)
{
    static uint32_t last_nav_time = 0;
    uint32_t now = millis();
    if (now - last_nav_time < 50)  /* 20Hz */
        return;
    last_nav_time = now;

    UwbData_t uwb_data;
    float fused_x, fused_y, fused_yaw;

    uwb_get_position(&uwb_data);

    if (uwb_data.valid) {
        g_sensor_data.uwb_x = uwb_data.x;
        g_sensor_data.uwb_y = uwb_data.y;
        g_sensor_data.uwb_valid = uwb_data.valid;
    }

    sensor_fusion(&fused_x, &fused_y, &fused_yaw,
                  g_sensor_data.uwb_x, g_sensor_data.uwb_y,
                  g_sensor_data.uwb_valid, g_sensor_data.yaw);

    motion_control_update(fused_x, fused_y, fused_yaw);
}

/* Motor process — called from main loop */
void motor_process(void)
{
    static uint32_t last_motor_time = 0;
    uint32_t now = millis();
    if (now - last_motor_time < 20)  /* 50Hz */
        return;
    last_motor_time = now;

    stepper_process();

    if (g_motion_cmd.valid) {
        differential_drive(g_motion_cmd.linear_velocity,
                          g_motion_cmd.angular_velocity);
    } else {
        differential_drive(0.0f, 0.0f);
    }
}

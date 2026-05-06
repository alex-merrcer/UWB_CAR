#include "pid_controller.h"

static float pid_clampf(float value, float min_value, float max_value)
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

void pid_init(PIDController_t *pid, float kp, float ki, float kd)
{
    if (pid == 0)
    {
        return;
    }

    pid->kp = kp;
    pid->ki = ki;
    pid->kd = kd;
    pid->integral = 0.0f;
    pid->previous_error = 0.0f;
    pid->output_min = -1.0f;
    pid->output_max = 1.0f;
    pid->integral_min = -1.0f;
    pid->integral_max = 1.0f;
    pid->initialized = 0U;
}

void pid_set_limits(PIDController_t *pid, float output_min, float output_max)
{
    if (pid == 0)
    {
        return;
    }

    pid->output_min = output_min;
    pid->output_max = output_max;
}

void pid_set_integral_limits(PIDController_t *pid, float integral_min, float integral_max)
{
    if (pid == 0)
    {
        return;
    }

    pid->integral_min = integral_min;
    pid->integral_max = integral_max;
}

void pid_reset(PIDController_t *pid)
{
    if (pid == 0)
    {
        return;
    }

    pid->integral = 0.0f;
    pid->previous_error = 0.0f;
    pid->initialized = 0U;
}

float pid_update(PIDController_t *pid, float error, float dt_s)
{
    float derivative = 0.0f;
    float output;

    if (pid == 0)
    {
        return 0.0f;
    }

    if (dt_s <= 0.0f)
    {
        dt_s = 0.02f;
    }

    if (!pid->initialized)
    {
        pid->previous_error = error;
        pid->initialized = 1U;
    }

    pid->integral += error * dt_s;
    pid->integral = pid_clampf(pid->integral, pid->integral_min, pid->integral_max);

    derivative = (error - pid->previous_error) / dt_s;
    output = (pid->kp * error) + (pid->ki * pid->integral) + (pid->kd * derivative);
    output = pid_clampf(output, pid->output_min, pid->output_max);

    pid->previous_error = error;

    return output;
}

float pid_update_measurement(PIDController_t *pid, float setpoint, float measurement, float dt_s)
{
    return pid_update(pid, setpoint - measurement, dt_s);
}

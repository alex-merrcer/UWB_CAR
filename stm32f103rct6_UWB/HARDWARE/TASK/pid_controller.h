#ifndef __PID_CONTROLLER_H
#define __PID_CONTROLLER_H

#include "sys.h"

typedef struct
{
    float kp;
    float ki;
    float kd;
    float integral;
    float previous_error;
    float output_min;
    float output_max;
    float integral_min;
    float integral_max;
    uint8_t initialized;
} PIDController_t;

void pid_init(PIDController_t *pid, float kp, float ki, float kd);
void pid_set_limits(PIDController_t *pid, float output_min, float output_max);
void pid_set_integral_limits(PIDController_t *pid, float integral_min, float integral_max);
void pid_reset(PIDController_t *pid);
float pid_update(PIDController_t *pid, float error, float dt_s);
float pid_update_measurement(PIDController_t *pid, float setpoint, float measurement, float dt_s);

#endif

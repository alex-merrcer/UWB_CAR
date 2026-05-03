#ifndef __PID_CONTROLLER_H
#define __PID_CONTROLLER_H

#include "sys.h"

/* PID controller structure */
typedef struct {
    float Kp;
    float Ki;
    float Kd;

    float setpoint;
    float process_value;
    float error;
    float last_error;
    float integral;
    float derivative;
    float output;

    float output_min;
    float output_max;
    float integral_min;
    float integral_max;

    uint8_t enabled;
    uint32_t last_time;
    float dt;
} PIDController_t;

/* Motion command structure */
typedef struct {
    float linear_velocity;
    float angular_velocity;
    float target_x;
    float target_y;
    uint8_t valid;
} MotionCommand_t;

/* PID functions */
void pid_init(PIDController_t *pid, float Kp, float Ki, float Kd);
void pid_set_limits(PIDController_t *pid, float output_min, float output_max);
void pid_set_integral_limits(PIDController_t *pid, float integral_min, float integral_max);
void pid_set_setpoint(PIDController_t *pid, float setpoint);
float pid_calculate(PIDController_t *pid, float process_value);
void pid_reset(PIDController_t *pid);
void pid_enable(PIDController_t *pid, uint8_t enable);

/* Motion control */
extern MotionCommand_t g_motion_cmd;
void motion_control_init(void);
void motion_control_update(float current_x, float current_y, float current_yaw);
void motion_control_set_target(float x, float y);

/* Main loop process functions */
void nav_process(void);
void motor_process(void);

#endif

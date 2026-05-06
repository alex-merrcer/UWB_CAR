#ifndef __STEPPER_H
#define __STEPPER_H

#include "encoder_feedback.h"
#include "nav_types.h"
#include "sys.h"
#include "tmc2209.h"

typedef struct
{
    float left_command_steps_per_s;
    float right_command_steps_per_s;
    float left_drive_steps_per_s;
    float right_drive_steps_per_s;
    float left_measured_steps_per_s;
    float right_measured_steps_per_s;
    uint8_t enabled;
} StepperStatus_t;

void stepper_init(void);
void stepper_enable(void);
void stepper_disable(void);
void stepper_process(uint32_t now_ms, const EncoderFeedback_t *encoder_feedback);
void stepper_apply_motion(const MotorSetpoint *command);
void stepper_stop(void);
void stepper_emergency_stop(void);
void differential_drive(float linear_vel, float angular_vel);
int32_t stepper_get_left_pos(void);
int32_t stepper_get_right_pos(void);
float stepper_get_left_steps_per_s(void);
float stepper_get_right_steps_per_s(void);
const StepperStatus_t *stepper_get_status(void);

#endif

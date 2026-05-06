#ifndef __SAFETY_MANAGER_H
#define __SAFETY_MANAGER_H

#include "encoder_feedback.h"
#include "nav_types.h"
#include "stepper.h"

void safety_manager_init(void);
void safety_manager_process(uint32_t now_ms, const UwbPose *uwb_pose, const PoseEstimate *pose,
                            const EncoderFeedback_t *encoder_feedback, const StepperStatus_t *stepper_status,
                            uint8_t mission_active);
void safety_manager_trigger_estop(void);
void safety_manager_clear_estop(void);
uint8_t safety_manager_should_stop(void);
uint8_t safety_manager_has_fault(void);
const SafetyStatus *safety_manager_get_status(void);

#endif

#ifndef __TELEMETRY_H
#define __TELEMETRY_H

#include "encoder_feedback.h"
#include "nav_types.h"
#include "navigator.h"

typedef struct
{
    const PoseEstimate *pose;
    const UwbPose *uwb_pose;
    const MissionRoute *route;
    const SafetyStatus *safety_status;
    const NavigatorStatus *navigator_status;
    const EncoderFeedback_t *encoder_feedback;
    Waypoint active_target;
    uint8_t target_valid;
    NavState nav_state;
} TelemetrySnapshot_t;

void telemetry_init(void);
void telemetry_rx_byte(uint8_t data);
void telemetry_process(uint32_t now_ms, const TelemetrySnapshot_t *snapshot);
uint8_t telemetry_is_calibration_mode(void);
uint8_t telemetry_get_manual_override(uint32_t now_ms, MotorSetpoint *command);

#endif

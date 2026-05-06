#ifndef __NAVIGATOR_H
#define __NAVIGATOR_H

#include "nav_types.h"

typedef struct
{
    float target_heading_deg;
    float heading_error_deg;
    float distance_error_m;
    uint8_t rotating_only;
} NavigatorStatus;

void navigator_init(void);
void navigator_process(uint32_t now_ms, const PoseEstimate *pose, const Waypoint *target, uint8_t target_valid);
void navigator_stop(void);
const MotorSetpoint *navigator_get_setpoint(void);
const NavigatorStatus *navigator_get_status(void);

#endif

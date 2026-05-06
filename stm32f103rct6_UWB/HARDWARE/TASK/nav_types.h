#ifndef __NAV_TYPES_H
#define __NAV_TYPES_H

#include "sys.h"

#define UWB_ANCHOR_COUNT        4U
#define MISSION_MAX_WAYPOINTS   8U

typedef struct
{
    int32_t dist_mm[UWB_ANCHOR_COUNT];
    float x_m;
    float y_m;
    uint8_t valid_mask;
    uint8_t solve_ok;
    uint8_t seq;
    uint8_t tag_addr;
    uint32_t rx_time_ms;
    uint8_t fresh;
    uint8_t stale;
    uint8_t fault;
} UwbPose;

typedef struct
{
    float x_m;
    float y_m;
    float yaw_deg;
    float raw_yaw_deg;
    float speed_mps;
    float yaw_rate_dps;
    uint8_t position_valid;
    uint8_t yaw_valid;
    uint8_t fresh;
    uint32_t update_time_ms;
} PoseEstimate;

typedef struct
{
    float x_m;
    float y_m;
} Waypoint;

typedef struct
{
    Waypoint points[MISSION_MAX_WAYPOINTS];
    uint8_t count;
    uint8_t index;
    uint8_t active;
    uint32_t updated_at_ms;
} MissionRoute;

typedef enum
{
    NAV_CMD_NONE = 0x00,
    NAV_CMD_SET_TARGET = 0x01,
    NAV_CMD_EMERGENCY_STOP = 0x02,
    NAV_CMD_RETURN_ORIGIN = 0x03,
    NAV_CMD_SET_ROUTE = 0x04
} NavCommandType;

typedef struct
{
    NavCommandType type;
    MissionRoute route;
    uint8_t valid;
    uint32_t rx_time_ms;
} NavCommand;

typedef enum
{
    NAV_STATE_INIT = 0,
    NAV_STATE_IDLE,
    NAV_STATE_WAIT_UWB,
    NAV_STATE_ALIGN,
    NAV_STATE_DRIVE,
    NAV_STATE_WAYPOINT_ARRIVED,
    NAV_STATE_MISSION_DONE,
    NAV_STATE_FAULT
} NavState;

typedef struct
{
    float linear_mps;
    float angular_rps;
    float left_steps_per_s;
    float right_steps_per_s;
    uint8_t enabled;
} MotorSetpoint;

typedef struct
{
    uint8_t fault_active;
    uint8_t estop_latched;
    uint8_t uwb_timeout;
    uint8_t uwb_unreliable;
    uint8_t insufficient_anchors;
    uint8_t pose_invalid;
    uint8_t solve_invalid;
    uint8_t motor_stall;
    uint8_t encoder_fault;
} SafetyStatus;

#endif

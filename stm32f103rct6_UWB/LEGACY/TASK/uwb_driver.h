#ifndef __UWB_DRIVER_H
#define __UWB_DRIVER_H

#include "sys.h"

typedef enum
{
    UWB_STATE_IDLE = 0,
    UWB_STATE_INITIALIZING,
    UWB_STATE_READY,
    UWB_STATE_ERROR
} UwbState_t;

typedef struct
{
    float x;
    float y;
    float z;
    float accuracy;
    uint8_t valid;
    uint32_t timestamp;
    UwbState_t state;
} UwbData_t;

void uwb_init(void);
void uwb_deinit(void);
UwbState_t uwb_get_state(void);
void uwb_get_position(UwbData_t *data);
void uwb_reset(void);
void uwb_set_update_rate(uint8_t rate);

#endif

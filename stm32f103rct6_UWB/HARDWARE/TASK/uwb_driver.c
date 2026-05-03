#include "uwb_driver.h"
#include "uwb_can.h"
#include "string.h"
#include "delay.h"

/* Global UWB data */
static UwbData_t g_uwb_data;
static UwbState_t g_uwb_state = UWB_STATE_IDLE;

void uwb_init(void)
{
    g_uwb_state = UWB_STATE_INITIALIZING;

    g_uwb_data.x = 0.0f;
    g_uwb_data.y = 0.0f;
    g_uwb_data.z = 0.0f;
    g_uwb_data.accuracy = 0.1f;
    g_uwb_data.valid = 0;
    g_uwb_data.timestamp = 0;
    g_uwb_data.state = UWB_STATE_INITIALIZING;

    delay_ms(1000);

    g_uwb_state = UWB_STATE_READY;
    g_uwb_data.state = UWB_STATE_READY;
}

void uwb_deinit(void)
{
    g_uwb_state = UWB_STATE_IDLE;
    g_uwb_data.state = UWB_STATE_IDLE;
}

UwbState_t uwb_get_state(void)
{
    return g_uwb_state;
}

/* Get position from CAN-received UWB data */
void uwb_get_position(UwbData_t *data)
{
    if (data == NULL) {
        return;
    }

    if (g_uwb_state != UWB_STATE_READY) {
        data->valid = 0;
        data->state = g_uwb_state;
        return;
    }

    UwbCanData_t *can_data = uwb_can_get_data();

    if (can_data->updated || can_data->valid) {
        g_uwb_data.x = can_data->x;
        g_uwb_data.y = can_data->y;
        g_uwb_data.z = can_data->z;
        g_uwb_data.valid = can_data->valid;
        g_uwb_data.timestamp = millis();
        g_uwb_data.state = UWB_STATE_READY;
        g_uwb_data.accuracy = 0.05f;

        memcpy(data, &g_uwb_data, sizeof(UwbData_t));
    } else {
        data->valid = 0;
        data->state = UWB_STATE_ERROR;
    }
}

void uwb_reset(void)
{
    g_uwb_state = UWB_STATE_INITIALIZING;
    delay_ms(500);
    g_uwb_state = UWB_STATE_READY;
}

void uwb_set_update_rate(uint8_t rate)
{
    (void)rate;
}

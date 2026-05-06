#include "uwb_driver.h"

#include "uwb_can.h"

static UwbState_t g_uwb_state = UWB_STATE_IDLE;

void uwb_init(void)
{
    g_uwb_state = UWB_STATE_READY;
}

void uwb_deinit(void)
{
    g_uwb_state = UWB_STATE_IDLE;
}

UwbState_t uwb_get_state(void)
{
    return g_uwb_state;
}

void uwb_get_position(UwbData_t *data)
{
    UwbPose pose;

    if (data == 0)
    {
        return;
    }

    uwb_can_get_pose(&pose);

    data->x = pose.x_m;
    data->y = pose.y_m;
    data->z = 0.0f;
    data->accuracy = pose.solve_ok ? 0.05f : 1.0f;
    data->valid = (pose.solve_ok && !pose.stale && !pose.fault && (uwb_can_count_valid_anchors(pose.valid_mask) >= 3U)) ? 1U : 0U;
    data->timestamp = pose.rx_time_ms;
    data->state = pose.fault ? UWB_STATE_ERROR : (data->valid ? UWB_STATE_READY : UWB_STATE_INITIALIZING);
}

void uwb_reset(void)
{
    uwb_can_init();
    g_uwb_state = UWB_STATE_READY;
}

void uwb_set_update_rate(uint8_t rate)
{
    (void)rate;
}

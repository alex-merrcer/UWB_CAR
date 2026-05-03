#include "uwb_can.h"
#include "can.h"
#include "board.h"

/* CAN IDs from UWB-standard module (standard 11-bit frames) */
#define CAN_ID_UWB_DIST    0x100
#define CAN_ID_UWB_LOC     0x101

/* Latest UWB data received via CAN */
static UwbCanData_t g_uwb_can_data;
static volatile uint8_t g_uwb_can_updated = 0;

void uwb_can_init(void)
{
    g_uwb_can_data.dist[0] = -1;
    g_uwb_can_data.dist[1] = -1;
    g_uwb_can_data.dist[2] = -1;
    g_uwb_can_data.dist[3] = -1;
    g_uwb_can_data.x = 0.0f;
    g_uwb_can_data.y = 0.0f;
    g_uwb_can_data.z = 0.0f;
    g_uwb_can_data.valid = 0;
    g_uwb_can_data.tag_addr = 0;
    g_uwb_can_data.updated = 0;
}

/* Called from CAN RX interrupt to parse UWB frames */
void uwb_can_rx_frame(uint32_t std_id, uint8_t *data, uint8_t dlc)
{
    if (std_id == CAN_ID_UWB_DIST && dlc >= 8)
    {
        /* Distance frame: 4 x int16 (mm) */
        g_uwb_can_data.dist[0] = (int16_t)((data[0] << 8) | data[1]);
        g_uwb_can_data.dist[1] = (int16_t)((data[2] << 8) | data[3]);
        g_uwb_can_data.dist[2] = (int16_t)((data[4] << 8) | data[5]);
        g_uwb_can_data.dist[3] = (int16_t)((data[6] << 8) | data[7]);
    }
    else if (std_id == CAN_ID_UWB_LOC && dlc >= 8)
    {
        /* Location frame: tag_addr + valid + x(cm) + y(cm) + result */
        g_uwb_can_data.tag_addr = data[0];
        g_uwb_can_data.valid = data[1];
        int16_t loc_x = (int16_t)((data[2] << 8) | data[3]);
        int16_t loc_y = (int16_t)((data[4] << 8) | data[5]);
        g_uwb_can_data.x = loc_x / 100.0f;
        g_uwb_can_data.y = loc_y / 100.0f;
        g_uwb_can_data.z = 0.0f;
        g_uwb_can_data.updated = 1;
        g_uwb_can_updated = 1;
    }
}

/* Process function called from main loop */
void uwb_can_process(void)
{
    /* Data is updated in ISR — nothing to poll */
}

uint8_t uwb_can_is_updated(void)
{
    uint8_t ret = g_uwb_can_updated;
    g_uwb_can_updated = 0;
    return ret;
}

UwbCanData_t* uwb_can_get_data(void)
{
    return &g_uwb_can_data;
}

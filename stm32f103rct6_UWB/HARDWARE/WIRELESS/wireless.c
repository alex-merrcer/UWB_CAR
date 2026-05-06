#include "wireless.h"

#define WIRELESS_FRAME_HEADER       0xAAU
#define WIRELESS_FRAME_MAX_LEN      40U

static volatile uint8_t g_frame_ready = 0U;
static volatile uint8_t g_frame_length = 0U;
static uint8_t g_frame_buffer[WIRELESS_FRAME_MAX_LEN];
static uint8_t g_rx_buffer[WIRELESS_FRAME_MAX_LEN];
static uint8_t g_rx_index = 0U;
static uint8_t g_expected_total = 0U;
static NavCommand g_pending_command;

static uint8_t wireless_checksum_ok(const uint8_t *frame, uint8_t total_length)
{
    uint8_t index;
    uint8_t checksum = 0U;

    for (index = 0U; index < (uint8_t)(total_length - 1U); ++index)
    {
        checksum = (uint8_t)(checksum + frame[index]);
    }

    return (checksum == frame[total_length - 1U]) ? 1U : 0U;
}

static void wireless_reset_rx(void)
{
    g_rx_index = 0U;
    g_expected_total = 0U;
}

static void wireless_set_single_route(NavCommand *command, float x_m, float y_m, uint32_t now_ms, NavCommandType type)
{
    command->type = type;
    command->route.points[0].x_m = x_m;
    command->route.points[0].y_m = y_m;
    command->route.count = 1U;
    command->route.index = 0U;
    command->route.active = 1U;
    command->route.updated_at_ms = now_ms;
    command->valid = 1U;
    command->rx_time_ms = now_ms;
}

void wireless_init(void)
{
    g_frame_ready = 0U;
    g_frame_length = 0U;
    wireless_reset_rx();

    g_pending_command.type = NAV_CMD_NONE;
    g_pending_command.route.count = 0U;
    g_pending_command.route.index = 0U;
    g_pending_command.route.active = 0U;
    g_pending_command.route.updated_at_ms = 0U;
    g_pending_command.valid = 0U;
    g_pending_command.rx_time_ms = 0U;
}

void wireless_rx_byte(uint8_t data)
{
    if (g_rx_index == 0U)
    {
        if (data == WIRELESS_FRAME_HEADER)
        {
            g_rx_buffer[g_rx_index++] = data;
        }
        return;
    }

    if (g_rx_index == 1U)
    {
        if ((data < 2U) || ((uint8_t)(data + 2U) > WIRELESS_FRAME_MAX_LEN))
        {
            wireless_reset_rx();
            return;
        }

        g_rx_buffer[g_rx_index++] = data;
        g_expected_total = (uint8_t)(data + 2U);
        return;
    }

    if (g_rx_index < WIRELESS_FRAME_MAX_LEN)
    {
        g_rx_buffer[g_rx_index++] = data;
    }
    else
    {
        wireless_reset_rx();
        return;
    }

    if ((g_expected_total != 0U) && (g_rx_index >= g_expected_total))
    {
        if (!g_frame_ready && wireless_checksum_ok(g_rx_buffer, g_expected_total))
        {
            uint8_t index;

            for (index = 0U; index < g_expected_total; ++index)
            {
                g_frame_buffer[index] = g_rx_buffer[index];
            }
            g_frame_length = g_expected_total;
            g_frame_ready = 1U;
        }

        wireless_reset_rx();
    }
}

void wireless_process(uint32_t now_ms)
{
    uint8_t local_frame[WIRELESS_FRAME_MAX_LEN];
    uint8_t frame_length;
    uint8_t length_field;
    uint8_t command_id;
    uint8_t index;

    if (!g_frame_ready)
    {
        return;
    }

    INTX_DISABLE();
    frame_length = g_frame_length;
    for (index = 0U; index < frame_length; ++index)
    {
        local_frame[index] = g_frame_buffer[index];
    }
    g_frame_ready = 0U;
    g_frame_length = 0U;
    INTX_ENABLE();

    if ((frame_length < 4U) || (local_frame[0] != WIRELESS_FRAME_HEADER))
    {
        return;
    }

    length_field = local_frame[1];
    command_id = local_frame[2];

    g_pending_command.valid = 0U;
    g_pending_command.route.count = 0U;
    g_pending_command.route.index = 0U;
    g_pending_command.route.active = 0U;
    g_pending_command.route.updated_at_ms = 0U;
    g_pending_command.rx_time_ms = now_ms;
    g_pending_command.type = NAV_CMD_NONE;

    if ((command_id == NAV_CMD_SET_TARGET) && (length_field == 6U))
    {
        int16_t x_cm = (int16_t)(((uint16_t)local_frame[3] << 8) | local_frame[4]);
        int16_t y_cm = (int16_t)(((uint16_t)local_frame[5] << 8) | local_frame[6]);
        wireless_set_single_route(&g_pending_command, ((float)x_cm) / 100.0f, ((float)y_cm) / 100.0f, now_ms, NAV_CMD_SET_TARGET);
    }
    else if ((command_id == NAV_CMD_EMERGENCY_STOP) && (length_field == 2U))
    {
        g_pending_command.type = NAV_CMD_EMERGENCY_STOP;
        g_pending_command.valid = 1U;
    }
    else if ((command_id == NAV_CMD_RETURN_ORIGIN) && (length_field == 2U))
    {
        wireless_set_single_route(&g_pending_command, 0.0f, 0.0f, now_ms, NAV_CMD_RETURN_ORIGIN);
    }
    else if ((command_id == NAV_CMD_SET_ROUTE) && (length_field >= 7U))
    {
        uint8_t point_count = local_frame[3];
        uint8_t expected_length = (uint8_t)(3U + (4U * point_count));

        if ((point_count != 0U) && (point_count <= MISSION_MAX_WAYPOINTS) && (length_field == expected_length))
        {
            g_pending_command.type = NAV_CMD_SET_ROUTE;
            g_pending_command.route.count = point_count;
            g_pending_command.route.index = 0U;
            g_pending_command.route.active = 1U;
            g_pending_command.route.updated_at_ms = now_ms;
            g_pending_command.valid = 1U;

            for (index = 0U; index < point_count; ++index)
            {
                uint8_t offset = (uint8_t)(4U + (index * 4U));
                int16_t x_cm = (int16_t)(((uint16_t)local_frame[offset] << 8) | local_frame[offset + 1U]);
                int16_t y_cm = (int16_t)(((uint16_t)local_frame[offset + 2U] << 8) | local_frame[offset + 3U]);

                g_pending_command.route.points[index].x_m = ((float)x_cm) / 100.0f;
                g_pending_command.route.points[index].y_m = ((float)y_cm) / 100.0f;
            }
        }
    }
}

uint8_t wireless_fetch_command(NavCommand *command)
{
    if ((command == 0) || !g_pending_command.valid)
    {
        return 0U;
    }

    INTX_DISABLE();
    *command = g_pending_command;
    g_pending_command.valid = 0U;
    INTX_ENABLE();

    return 1U;
}

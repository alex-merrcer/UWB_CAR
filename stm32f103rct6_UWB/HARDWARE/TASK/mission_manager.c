#include "mission_manager.h"
#include "app_config.h"

static MissionRoute g_route;
static NavState g_state = NAV_STATE_INIT;
static uint32_t g_arrival_hold_start_ms = 0U;
static uint32_t g_waypoint_pause_until_ms = 0U;

static void mission_clear_route(void)
{
    uint8_t index;

    for (index = 0U; index < MISSION_MAX_WAYPOINTS; ++index)
    {
        g_route.points[index].x_m = 0.0f;
        g_route.points[index].y_m = 0.0f;
    }

    g_route.count = 0U;
    g_route.index = 0U;
    g_route.active = 0U;
    g_route.updated_at_ms = 0U;
    g_arrival_hold_start_ms = 0U;
    g_waypoint_pause_until_ms = 0U;
}

static void mission_start_pause(uint32_t now_ms)
{
    g_waypoint_pause_until_ms = now_ms + app_config_get()->waypoint_pause_ms;
    g_arrival_hold_start_ms = 0U;
    g_state = NAV_STATE_WAYPOINT_ARRIVED;
}

void mission_manager_init(void)
{
    mission_clear_route();
    g_state = NAV_STATE_IDLE;
}

void mission_manager_apply_command(const NavCommand *command)
{
    uint8_t index;

    if ((command == 0) || !command->valid)
    {
        return;
    }

    if (command->type == NAV_CMD_EMERGENCY_STOP)
    {
        mission_clear_route();
        g_state = NAV_STATE_IDLE;
        return;
    }

    mission_clear_route();

    if ((command->type == NAV_CMD_SET_TARGET) ||
        (command->type == NAV_CMD_RETURN_ORIGIN) ||
        (command->type == NAV_CMD_SET_ROUTE))
    {
        g_route.count = command->route.count;
        if (g_route.count > MISSION_MAX_WAYPOINTS)
        {
            g_route.count = MISSION_MAX_WAYPOINTS;
        }

        for (index = 0U; index < g_route.count; ++index)
        {
            g_route.points[index] = command->route.points[index];
        }

        g_route.index = 0U;
        g_route.active = (g_route.count > 0U) ? 1U : 0U;
        g_route.updated_at_ms = command->rx_time_ms;
        g_state = g_route.active ? NAV_STATE_WAIT_UWB : NAV_STATE_IDLE;
    }
}

void mission_manager_process(uint32_t now_ms, const PoseEstimate *pose, uint8_t navigation_blocked, uint8_t fault_active)
{
    if (fault_active)
    {
        g_state = NAV_STATE_FAULT;
        return;
    }

    if (!g_route.active || (g_route.count == 0U))
    {
        g_state = NAV_STATE_IDLE;
        return;
    }

    if ((g_waypoint_pause_until_ms != 0U) && (now_ms < g_waypoint_pause_until_ms))
    {
        g_state = NAV_STATE_WAYPOINT_ARRIVED;
        return;
    }

    if ((g_waypoint_pause_until_ms != 0U) && (now_ms >= g_waypoint_pause_until_ms))
    {
        g_waypoint_pause_until_ms = 0U;

        if ((g_route.index + 1U) < g_route.count)
        {
            g_route.index++;
        }
        else
        {
            g_route.active = 0U;
            g_state = NAV_STATE_MISSION_DONE;
            return;
        }
    }

    if (navigation_blocked || (pose == 0) || !pose->position_valid || !pose->yaw_valid)
    {
        g_state = NAV_STATE_WAIT_UWB;
        return;
    }

    if (g_route.index < g_route.count)
    {
        float dx_m = g_route.points[g_route.index].x_m - pose->x_m;
        float dy_m = g_route.points[g_route.index].y_m - pose->y_m;
        float distance_m = sqrtf((dx_m * dx_m) + (dy_m * dy_m));
        const AppConfig_t *config = app_config_get();

        if (distance_m <= config->final_accept_radius_m)
        {
            mission_start_pause(now_ms);
            return;
        }

        if (distance_m <= config->arrival_radius_m)
        {
            if (g_arrival_hold_start_ms == 0U)
            {
                g_arrival_hold_start_ms = now_ms;
            }
            else if ((now_ms - g_arrival_hold_start_ms) >= config->arrival_hold_ms)
            {
                mission_start_pause(now_ms);
                return;
            }
        }
        else
        {
            g_arrival_hold_start_ms = 0U;
        }
    }

    g_state = NAV_STATE_DRIVE;
}

void mission_manager_update_nav_mode(uint8_t aligning)
{
    if ((g_state == NAV_STATE_DRIVE) || (g_state == NAV_STATE_ALIGN))
    {
        g_state = aligning ? NAV_STATE_ALIGN : NAV_STATE_DRIVE;
    }
}

uint8_t mission_manager_get_active_target(Waypoint *target)
{
    if ((target == 0) ||
        !g_route.active ||
        (g_route.count == 0U) ||
        (g_route.index >= g_route.count) ||
        (g_state == NAV_STATE_FAULT) ||
        (g_state == NAV_STATE_MISSION_DONE) ||
        (g_state == NAV_STATE_WAYPOINT_ARRIVED))
    {
        return 0U;
    }

    *target = g_route.points[g_route.index];
    return 1U;
}

uint8_t mission_manager_has_active_route(void)
{
    return (g_route.active && (g_route.count > 0U)) ? 1U : 0U;
}

NavState mission_manager_get_state(void)
{
    return g_state;
}

const MissionRoute *mission_manager_get_route(void)
{
    return &g_route;
}

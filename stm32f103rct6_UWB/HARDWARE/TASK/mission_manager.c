/*
 * ============================================================================
 * 文件名：mission_manager.c
 * ============================================================================
 * 【文件功能】导航任务与航点状态机实现
 * 【在系统中的角色】
 *   管理"目标点集合"和"当前任务状态"，上层只需下发命令，
 *   下层（navigator）只需查询当前目标即可。
 *   被 main.c 在主循环中调用 mission_manager_process()。
 * 【状态机详解】
 *   INIT           — 系统初始化中
 *   IDLE           — 空闲，无活跃航线
 *   WAIT_UWB       — 等待 UWB 定位数据就绪
 *   ALIGN          — 原地旋转对准目标方向
 *   DRIVE          — 向目标航点行驶
 *   WAYPOINT_ARRIVED — 到达航点，短暂停顿后切换下一个
 *   MISSION_DONE   — 所有航点到达，任务完成
 *   FAULT          — 安全故障，停止运动
 * 【到点判定逻辑】
 *   1. 距离 < final_accept_radius_m（8cm）→ 直接判定到达
 *   2. 距离 < arrival_radius_m（15cm）→ 持续 arrival_hold_ms（300ms）后判定到达
 *   3. 到达后进入 waypoint_pause_ms（150ms）停顿，然后切换下一个航点
 * 【调用链】
 *   wireless/telemetry → mission_manager_apply_command() → 更新航线
 *   main loop → mission_manager_process() → 状态机更新
 *   main loop → mission_manager_get_active_target() → 获取当前目标
 *   main loop → navigator_process() → 使用目标航点导航
 * ============================================================================
 */
#include "mission_manager.h"
#include "app_config.h"

/* ---- 全局状态 ---- */
static MissionRoute g_route;                         /* 当前航线 */
static NavState g_state = NAV_STATE_INIT;            /* 状态机状态 */
static uint32_t g_arrival_hold_start_ms = 0U;       /* 到点保持开始时间 */
static uint32_t g_waypoint_pause_until_ms = 0U;     /* 航点停顿结束时间 */

/*
 * 【函数】mission_clear_route
 * 【功能】清空当前航线与相关状态
 * 【说明】重置所有航点坐标、索引、计数和定时器
 */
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

/*
 * 【函数】mission_start_pause
 * 【功能】启动到达航点后的短暂停顿
 * 【参数】now_ms — 当前系统时间
 * 【说明】停顿期间状态保持 WAYPOINT_ARRIVED，停顿结束后切换下一个航点
 */
static void mission_start_pause(uint32_t now_ms)
{
    g_waypoint_pause_until_ms = now_ms + app_config_get()->waypoint_pause_ms;
    g_arrival_hold_start_ms = 0U;
    g_state = NAV_STATE_WAYPOINT_ARRIVED;
}

/*
 * 【函数】mission_manager_init
 * 【功能】初始化任务管理器
 */
void mission_manager_init(void)
{
    mission_clear_route();
    g_state = NAV_STATE_IDLE;
}

/*
 * 【函数】mission_manager_apply_command
 * 【功能】应用导航命令（无线/遥测下发）
 * 【参数】command — NavCommand 指针
 * 【命令处理】
 *   EMERGENCY_STOP — 清空航线，回到 IDLE
 *   SET_TARGET     — 设置单航点航线
 *   RETURN_ORIGIN  — 设置返回原点航线（坐标 0,0）
 *   SET_ROUTE      — 设置多航点航线
 */
void mission_manager_apply_command(const NavCommand *command)
{
    uint8_t index;

    if ((command == 0) || !command->valid)
    {
        return;
    }

    /* 急停命令：清空航线，回到空闲 */
    if (command->type == NAV_CMD_EMERGENCY_STOP)
    {
        mission_clear_route();
        g_state = NAV_STATE_IDLE;
        return;
    }

    /* 其余命令：覆盖旧航线 */
    mission_clear_route();

    if ((command->type == NAV_CMD_SET_TARGET) ||
        (command->type == NAV_CMD_RETURN_ORIGIN) ||
        (command->type == NAV_CMD_SET_ROUTE))
    {
        /* 复制航点数据 */
        g_route.count = command->route.count;
        if (g_route.count > MISSION_MAX_WAYPOINTS)
        {
            g_route.count = MISSION_MAX_WAYPOINTS;   /* 防止越界 */
        }

        for (index = 0U; index < g_route.count; ++index)
        {
            g_route.points[index] = command->route.points[index];
        }

        g_route.index = 0U;   /* 从第 0 个航点开始 */
        g_route.active = (g_route.count > 0U) ? 1U : 0U;
        g_route.updated_at_ms = command->rx_time_ms;
        /* 有航点则进入等待 UWB 状态，否则回到空闲 */
        g_state = g_route.active ? NAV_STATE_WAIT_UWB : NAV_STATE_IDLE;
    }
}

/*
 * 【函数】mission_manager_process
 * 【功能】任务状态机主函数（主循环周期调用）
 * 【参数】
 *   now_ms            — 当前系统时间
 *   pose              — 当前位姿估计
 *   navigation_blocked — 导航阻塞标志（安全模块设置）
 *   fault_active       — 故障激活标志
 * 【状态流转逻辑】
 *   1. 故障激活 → FAULT
 *   2. 无活跃航线 → IDLE
 *   3. 航点停顿中 → 等待停顿结束
 *   4. 停顿结束 → 切换下一个航点或完成任务
 *   5. 位姿无效或被阻塞 → WAIT_UWB
 *   6. 距离 < final_accept_radius → 直接到达
 *   7. 距离 < arrival_radius 且持续 arrival_hold_ms → 到达
 *   8. 其他 → DRIVE
 */
void mission_manager_process(uint32_t now_ms, const PoseEstimate *pose, uint8_t navigation_blocked, uint8_t fault_active)
{
    /* 故障激活时直接进入 FAULT 状态 */
    if (fault_active)
    {
        g_state = NAV_STATE_FAULT;
        return;
    }

    /* 无活跃航线时回到 IDLE */
    if (!g_route.active || (g_route.count == 0U))
    {
        g_state = NAV_STATE_IDLE;
        return;
    }

    /* ---- 航点停顿逻辑 ---- */
    /* 停顿中：继续等待 */
    if ((g_waypoint_pause_until_ms != 0U) && (now_ms < g_waypoint_pause_until_ms))
    {
        g_state = NAV_STATE_WAYPOINT_ARRIVED;
        return;
    }

    /* 停顿结束：切换下一个航点或完成任务 */
    if ((g_waypoint_pause_until_ms != 0U) && (now_ms >= g_waypoint_pause_until_ms))
    {
        g_waypoint_pause_until_ms = 0U;

        if ((g_route.index + 1U) < g_route.count)
        {
            g_route.index++;   /* 切换到下一个航点 */
        }
        else
        {
            /* 所有航点到达，任务完成 */
            g_route.active = 0U;
            g_state = NAV_STATE_MISSION_DONE;
            return;
        }
    }

    /* ---- 等待位姿数据 ---- */
    /* 位姿无效或被安全模块阻塞时，等待 UWB 数据 */
    if (navigation_blocked || (pose == 0) || !pose->position_valid || !pose->yaw_valid)
    {
        g_state = NAV_STATE_WAIT_UWB;
        return;
    }

    /* ---- 到点判定 ---- */
    if (g_route.index < g_route.count)
    {
        float dx_m = g_route.points[g_route.index].x_m - pose->x_m;
        float dy_m = g_route.points[g_route.index].y_m - pose->y_m;
        float distance_m = sqrtf((dx_m * dx_m) + (dy_m * dy_m));
        const AppConfig_t *config = app_config_get();

        /* 条件 1：进入最终接受半径（8cm），直接判定到达 */
        if (distance_m <= config->final_accept_radius_m)
        {
            mission_start_pause(now_ms);
            return;
        }

        /* 条件 2：进入到点半径（15cm），持续保持 arrival_hold_ms（300ms）后判定到达 */
        if (distance_m <= config->arrival_radius_m)
        {
            if (g_arrival_hold_start_ms == 0U)
            {
                g_arrival_hold_start_ms = now_ms;   /* 首次进入，开始计时 */
            }
            else if ((now_ms - g_arrival_hold_start_ms) >= config->arrival_hold_ms)
            {
                mission_start_pause(now_ms);   /* 持续时间足够，判定到达 */
                return;
            }
        }
        else
        {
            g_arrival_hold_start_ms = 0U;   /* 离开到点半径，重置计时 */
        }
    }

    /* 默认状态：向目标行驶 */
    g_state = NAV_STATE_DRIVE;
}

/*
 * 【函数】mission_manager_update_nav_mode
 * 【功能】更新导航子状态（ALIGN 或 DRIVE）
 * 【参数】aligning — 1=正在对准，0=正在行驶
 * 【说明】由 main.c 根据 navigator 的 rotating_only 标志调用
 */
void mission_manager_update_nav_mode(uint8_t aligning)
{
    if ((g_state == NAV_STATE_DRIVE) || (g_state == NAV_STATE_ALIGN))
    {
        g_state = aligning ? NAV_STATE_ALIGN : NAV_STATE_DRIVE;
    }
}

/*
 * 【函数】mission_manager_get_active_target
 * 【功能】获取当前目标航点
 * 【参数】target — 输出参数，存放目标航点坐标
 * 【返回】1=成功获取，0=无可用目标
 * 【说明】在 FAULT、MISSION_DONE、WAYPOINT_ARRIVED 状态下不提供目标
 */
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

/*
 * 【函数】mission_manager_has_active_route
 * 【功能】查询是否有活跃航线
 * 【返回】1=有活跃航线，0=无
 */
uint8_t mission_manager_has_active_route(void)
{
    return (g_route.active && (g_route.count > 0U)) ? 1U : 0U;
}

/*
 * 【函数】mission_manager_get_state
 * 【功能】获取状态机当前状态
 */
NavState mission_manager_get_state(void)
{
    return g_state;
}

/*
 * 【函数】mission_manager_get_route
 * 【功能】获取当前航线的只读指针
 */
const MissionRoute *mission_manager_get_route(void)
{
    return &g_route;
}

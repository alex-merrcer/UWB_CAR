/*
 * ============================================================================
 * 文件名：mission_manager.h
 * ============================================================================
 * 【文件功能】导航任务与航点管理接口定义
 * 【在系统中的角色】
 *   被 main.c 包含，管理航线状态机和航点切换逻辑。
 *   上层通过 apply_command() 下发命令，下层通过 get_active_target() 查询目标。
 * 【状态机】
 *   INIT → IDLE → WAIT_UWB → ALIGN → DRIVE → WAYPOINT_ARRIVED → MISSION_DONE
 *   任意状态 → FAULT（安全故障）
 * 【核心接口】
 *   - mission_manager_init()          — 初始化任务管理器
 *   - mission_manager_apply_command() — 应用导航命令（无线/遥测下发）
 *   - mission_manager_process()       — 周期状态机更新
 *   - mission_manager_get_active_target() — 获取当前目标航点
 *   - mission_manager_has_active_route()  — 查询是否有活跃航线
 *   - mission_manager_get_state()     — 获取状态机状态
 * ============================================================================
 */
#ifndef __MISSION_MANAGER_H
#define __MISSION_MANAGER_H

#include "nav_types.h"

void mission_manager_init(void);
void mission_manager_apply_command(const NavCommand *command);
void mission_manager_process(uint32_t now_ms, const PoseEstimate *pose, uint8_t navigation_blocked, uint8_t fault_active);
void mission_manager_update_nav_mode(uint8_t aligning);
uint8_t mission_manager_get_active_target(Waypoint *target);
uint8_t mission_manager_has_active_route(void);
NavState mission_manager_get_state(void);
const MissionRoute *mission_manager_get_route(void);

#endif

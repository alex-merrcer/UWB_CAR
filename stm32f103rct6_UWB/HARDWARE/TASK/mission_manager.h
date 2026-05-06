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

#ifndef __UWB_CAN_H
#define __UWB_CAN_H

#include "nav_types.h"

void uwb_can_init(void);
void uwb_can_process(uint32_t now_ms);
void uwb_can_rx_frame(uint32_t std_id, const uint8_t *data, uint8_t dlc);
void uwb_can_get_pose(UwbPose *pose);
uint8_t uwb_can_consume_fresh(UwbPose *pose);
uint8_t uwb_can_count_valid_anchors(uint8_t valid_mask);

#endif

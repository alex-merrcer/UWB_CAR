#ifndef __POSE_ESTIMATOR_H
#define __POSE_ESTIMATOR_H

#include "nav_types.h"

void pose_estimator_init(void);
void pose_estimator_process(uint32_t now_ms);
const PoseEstimate *pose_estimator_get_pose(void);

#endif

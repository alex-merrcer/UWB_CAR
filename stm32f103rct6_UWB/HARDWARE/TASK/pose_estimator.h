/*
 * ============================================================================
 * 文件名：pose_estimator.h
 * ============================================================================
 * 【文件功能】位姿估计模块接口定义
 * 【在系统中的角色】
 *   被 navigator.c 和 telemetry.c 包含，提供融合后的位姿数据。
 *   内部融合 UWB 位置 + GY95 航向 + 编码器速度。
 * 【核心接口】
 *   - pose_estimator_init()   — 初始化位姿估计器
 *   - pose_estimator_process() — 周期更新（主循环调用）
 *   - pose_estimator_get_pose() — 获取位姿快照
 * 【输出内容】
 *   PoseEstimate 结构体包含：位置(x,y)、航向角、速度、角速度、有效性标志
 * ============================================================================
 */
#ifndef __POSE_ESTIMATOR_H
#define __POSE_ESTIMATOR_H

#include "nav_types.h"

void pose_estimator_init(void);
void pose_estimator_process(uint32_t now_ms);
const PoseEstimate *pose_estimator_get_pose(void);

#endif

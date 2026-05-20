/*
 * ============================================================================
 * 文件名：safety_manager.h
 * ============================================================================
 * 【文件功能】安全保护管理器接口定义
 * 【在系统中的角色】
 *   被 main.c 包含，集中处理所有安全相关检测：
 *   - UWB 数据超时/不可靠
 *   - 基站数量不足
 *   - 位姿无效
 *   - 电机堵转
 *   - 编码器故障
 *   - 急停锁定
 * 【核心接口】
 *   - safety_manager_init()          — 初始化安全状态
 *   - safety_manager_process()       — 周期安全检查
 *   - safety_manager_trigger_estop() — 触发急停锁定
 *   - safety_manager_clear_estop()   — 清除急停锁定
 *   - safety_manager_should_stop()   — 查询是否应停止运动
 *   - safety_manager_has_fault()     — 查询是否有故障
 *   - safety_manager_get_status()    — 获取安全状态快照
 *   - safety_manager_get_mask()      — 将状态转换为位掩码（遥测用）
 * ============================================================================
 */
#ifndef __SAFETY_MANAGER_H
#define __SAFETY_MANAGER_H

#include "encoder_feedback.h"
#include "nav_types.h"
#include "stepper.h"

void safety_manager_init(void);
void safety_manager_process(uint32_t now_ms, const UwbPose *uwb_pose, const PoseEstimate *pose,
                            const EncoderFeedback_t *encoder_feedback, const StepperStatus_t *stepper_status,
                            uint8_t mission_active);
void safety_manager_trigger_estop(void);
void safety_manager_clear_estop(void);
uint8_t safety_manager_should_stop(void);
uint8_t safety_manager_has_fault(void);
const SafetyStatus *safety_manager_get_status(void);
uint16_t safety_manager_get_mask(const SafetyStatus *status);

#endif

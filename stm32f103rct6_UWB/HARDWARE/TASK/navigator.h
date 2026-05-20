/*
 * ============================================================================
 * 文件名：navigator.h
 * ============================================================================
 * 【文件功能】导航控制器接口定义
 * 【在系统中的角色】
 *   被 mission_manager.c 包含，根据当前位姿和目标航点计算运动控制命令。
 *   输出 MotorSetpoint 供 stepper.c 执行。
 * 【控制策略】
 *   双环 PID 控制：
 *   - 距离环：距离误差 → 线速度（只前进不后退）
 *   - 航向环：角度误差 → 角速度
 *   加上接近目标时的速度整形和原地对准模式。
 * 【核心接口】
 *   - navigator_init()        — 初始化 PID 控制器
 *   - navigator_process()     — 周期计算运动命令
 *   - navigator_stop()        — 停止并重置
 *   - navigator_get_setpoint() — 获取运动命令
 *   - navigator_get_status()  — 获取导航状态
 * ============================================================================
 */
#ifndef __NAVIGATOR_H
#define __NAVIGATOR_H

#include "nav_types.h"

/*
 * 【结构体】NavigatorStatus — 导航控制器状态
 * 【字段说明】
 *   target_heading_deg — 目标航向角（°，指向目标点的方向）
 *   heading_error_deg  — 航向误差（°，正=目标在左侧）
 *   distance_error_m   — 距离误差（m，到目标点的距离）
 *   rotating_only      — 原地对准标志（1=只旋转不前进）
 */
typedef struct
{
    float target_heading_deg;   /* 目标航向角（°） */
    float heading_error_deg;    /* 航向误差（°） */
    float distance_error_m;     /* 距离误差（m） */
    uint8_t rotating_only;      /* 原地对准标志 */
} NavigatorStatus;

void navigator_init(void);
void navigator_process(uint32_t now_ms, const PoseEstimate *pose, const Waypoint *target, uint8_t target_valid);
void navigator_stop(void);
const MotorSetpoint *navigator_get_setpoint(void);
const NavigatorStatus *navigator_get_status(void);

#endif

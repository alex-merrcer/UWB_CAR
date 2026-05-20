/*
 * ============================================================================
 * 文件名：uwb_can.h
 * ============================================================================
 * 【文件功能】UWB 定位 CAN 协议解析接口定义
 * 【在系统中的角色】
 *   被 can.c 的接收中断调用，解析 F4 侧下发的 UWB 数据帧。
 *   对外提供 UwbPose 结构体，供 pose_estimator.c 使用。
 * 【CAN 帧协议】
 *   0x100 — 距离帧：4 个基站距离（各 2 字节 int16，单位 mm）
 *   0x101 — 定位帧：标签地址 + 有效掩码 + 坐标(cm) + 解算标志 + 序号
 * 【核心接口】
 *   - uwb_can_rx_frame()      — CAN 接收中断调用，解析并缓存数据
 *   - uwb_can_consume_fresh()  — 消费最新数据（读后清除 fresh 标志）
 *   - uwb_can_get_pose()       — 获取当前缓存的 UwbPose 快照
 * ============================================================================
 */
#ifndef __UWB_CAN_H
#define __UWB_CAN_H

#include "nav_types.h"

void uwb_can_init(void);       /* 初始化 UWB CAN 缓存 */
void uwb_can_process(uint32_t now_ms); /* 周期处理，更新 stale/fault 状态 */
void uwb_can_rx_frame(uint32_t std_id, const uint8_t *data, uint8_t dlc); /* CAN 帧解析 */
void uwb_can_get_pose(UwbPose *pose);  /* 获取 UwbPose 快照 */
uint8_t uwb_can_consume_fresh(UwbPose *pose); /* 消费最新数据 */
uint8_t uwb_can_count_valid_anchors(uint8_t valid_mask); /* 统计有效基站数 */

#endif

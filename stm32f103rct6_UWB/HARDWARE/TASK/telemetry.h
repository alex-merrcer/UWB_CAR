/*
 * ============================================================================
 * 文件名：telemetry.h
 * ============================================================================
 * 【文件功能】遥测与标定命令接口定义
 * 【在系统中的角色】
 *   被 main.c 包含，提供上位机通信、状态回传、标定模式和手动控制。
 *   通过 USART2 与上位机交互。
 * 【通信协议】
 *   接收帧：[0x55][LEN][CMD][PAYLOAD...][CHK]
 *   发送帧：[0x5A][LEN][TYPE][PAYLOAD...][CHK]
 * 【支持的命令】
 *   PING             — 心跳查询
 *   STATUS_ONCE      — 请求单次状态回传
 *   CAL_MODE         — 进入/退出标定模式
 *   ZERO_IMU         — IMU 航向归零
 *   RESET_ENCODER    — 重置编码器计数
 *   MANUAL_DRIVE     — 手动驾驶控制
 *   SET_GEOMETRY     — 设置机械参数
 *   SET_ENCODER_INV  — 设置编码器方向
 *   SET_WHEEL_PI     — 设置轮速 PI 参数
 * 【回传帧类型】
 *   ACK   (0x81) — 命令应答
 *   STATE (0x82) — 控制器状态摘要
 *   MOTION(0x83) — 运动学与误差明细
 * 【核心接口】
 *   - telemetry_init()             — 初始化遥测模块
 *   - telemetry_rx_byte()          — 逐字节接收（USART2 中断调用）
 *   - telemetry_process()          — 周期处理（主循环调用）
 *   - telemetry_is_calibration_mode() — 查询是否在标定模式
 *   - telemetry_get_manual_override() — 获取手动驾驶命令
 * ============================================================================
 */
#ifndef __TELEMETRY_H
#define __TELEMETRY_H

#include "encoder_feedback.h"
#include "nav_types.h"
#include "navigator.h"

/*
 * 【结构体】TelemetrySnapshot_t — 遥测回传数据快照
 * 【说明】main.c 在调用 telemetry_process() 前组装此结构体，
 *         将各模块的状态指针集中传入，避免 telemetry 直接依赖所有模块。
 * 【字段说明】
 *   pose             — 位姿估计
 *   uwb_pose         — UWB 定位数据
 *   route            — 当前航线
 *   safety_status    — 安全状态
 *   navigator_status — 导航状态
 *   encoder_feedback — 编码器反馈
 *   active_target    — 当前目标航点
 *   target_valid     — 目标有效标志
 *   nav_state        — 导航状态机状态
 */
typedef struct
{
    const PoseEstimate *pose;
    const UwbPose *uwb_pose;
    const MissionRoute *route;
    const SafetyStatus *safety_status;
    const NavigatorStatus *navigator_status;
    const EncoderFeedback_t *encoder_feedback;
    Waypoint active_target;
    uint8_t target_valid;
    NavState nav_state;
} TelemetrySnapshot_t;

void telemetry_init(void);
void telemetry_rx_byte(uint8_t data);
void telemetry_process(uint32_t now_ms, const TelemetrySnapshot_t *snapshot);
uint8_t telemetry_is_calibration_mode(void);
uint8_t telemetry_get_manual_override(uint32_t now_ms, MotorSetpoint *command);

#endif

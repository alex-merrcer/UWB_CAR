/*
 * ============================================================================
 * 文件名：stepper.h
 * ============================================================================
 * 【文件功能】双步进电机驱动与闭环控制接口定义
 * 【在系统中的角色】
 *   被 main.c 和 navigator.c 包含，提供步进电机的初始化、运动控制和状态查询。
 *   内部通过 TIM2 中断生成 STEP 脉冲，通过编码器反馈做轮速闭环修正。
 * 【核心接口】
 *   - stepper_init()         — 初始化 GPIO、TMC2209、TIM2
 *   - stepper_enable/disable() — 使能/禁用驱动器
 *   - stepper_apply_motion() — 接收运动指令（线速度+角速度），转换为左右轮步频
 *   - stepper_process()      — 周期调用，执行轮速 PI 闭环修正
 *   - differential_drive()   — 差速驱动便捷接口
 *   - stepper_stop()         — 正常停车（带减速）
 *   - stepper_emergency_stop() — 紧急停车（立即停止，中断级安全）
 * 【状态快照】
 *   StepperStatus_t 包含指令步频、实际驱动步频、测量步频、使能状态
 * ============================================================================
 */
#ifndef __STEPPER_H
#define __STEPPER_H

#include "encoder_feedback.h"
#include "nav_types.h"
#include "sys.h"
#include "tmc2209.h"

/*
 * 【结构体】StepperStatus_t — 步进电机运行状态快照
 * 【用途】供上层模块（遥测、导航）查询当前电机状态
 * 【字段说明】
 *   left_command_steps_per_s   — 左轮指令步频（PI 修正前的目标值）
 *   right_command_steps_per_s  — 右轮指令步频
 *   left_drive_steps_per_s     — 左轮实际驱动步频（PI 修正后的值）
 *   right_drive_steps_per_s    — 右轮实际驱动步频
 *   left_measured_steps_per_s  — 左轮编码器测量步频
 *   right_measured_steps_per_s — 右轮编码器测量步频
 *   enabled                    — 驱动器使能状态（1=使能，0=禁用）
 */
typedef struct
{
    float left_command_steps_per_s;
    float right_command_steps_per_s;
    float left_drive_steps_per_s;
    float right_drive_steps_per_s;
    float left_measured_steps_per_s;
    float right_measured_steps_per_s;
    uint8_t enabled;
} StepperStatus_t;

void stepper_init(void);
void stepper_enable(void);
void stepper_disable(void);
void stepper_process(uint32_t now_ms, const EncoderFeedback_t *encoder_feedback);
void stepper_apply_motion(const MotorSetpoint *command);
void stepper_stop(void);
void stepper_emergency_stop(void);
void differential_drive(float linear_vel, float angular_vel);
int32_t stepper_get_left_pos(void);
int32_t stepper_get_right_pos(void);
float stepper_get_left_steps_per_s(void);
float stepper_get_right_steps_per_s(void);
const StepperStatus_t *stepper_get_status(void);

#endif

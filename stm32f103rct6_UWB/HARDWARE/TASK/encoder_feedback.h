/*
 * ============================================================================
 * 文件名：encoder_feedback.h
 * ============================================================================
 * 【文件功能】编码器反馈模块接口定义
 * 【在系统中的角色】
 *   被 stepper.c 和 pose_estimator.c 包含，提供左右轮编码器的速度和位置数据。
 *   内部使用 TIM3/TIM4 的正交编码器模式采集脉冲。
 * 【硬件连接】
 *   左轮编码器 → TIM3（PA6=A相, PA7=B相）
 *   右轮编码器 → TIM4（PB6=A相, PB7=B相）
 * 【核心接口】
 *   - encoder_feedback_init()         — 初始化编码器 GPIO 和定时器
 *   - encoder_feedback_process()      — 周期采样，计算速度和步频
 *   - encoder_feedback_reset_counts() — 重置计数器
 *   - encoder_feedback_get()          — 获取编码器数据快照
 * ============================================================================
 */
#ifndef __ENCODER_FEEDBACK_H
#define __ENCODER_FEEDBACK_H

#include "sys.h"

/*
 * 【结构体】EncoderFeedback_t — 编码器反馈数据
 * 【字段说明】
 *   left_count / right_count     — 累计脉冲计数（用于里程计）
 *   left_delta / right_delta     — 本周期脉冲增量（用于速度计算）
 *   left_speed_mps / right_speed_mps     — 左右轮线速度（m/s）
 *   left_steps_per_s / right_steps_per_s — 左右轮等效步频（步/s，供步进闭环）
 *   ready                        — 数据就绪标志（1=有有效数据）
 *   update_time_ms               — 最后更新时间戳
 */
typedef struct
{
    int32_t left_count;           /* 左轮累计脉冲 */
    int32_t right_count;          /* 右轮累计脉冲 */
    int16_t left_delta;           /* 左轮本周期增量 */
    int16_t right_delta;          /* 右轮本周期增量 */
    float left_speed_mps;         /* 左轮线速度（m/s） */
    float right_speed_mps;        /* 右轮线速度（m/s） */
    float left_steps_per_s;       /* 左轮等效步频（步/s） */
    float right_steps_per_s;      /* 右轮等效步频（步/s） */
    uint8_t ready;                /* 数据就绪标志 */
    uint32_t update_time_ms;      /* 最后更新时间 */
} EncoderFeedback_t;

void encoder_feedback_init(void);
void encoder_feedback_process(uint32_t now_ms);
void encoder_feedback_reset_counts(void);
const EncoderFeedback_t *encoder_feedback_get(void);

#endif

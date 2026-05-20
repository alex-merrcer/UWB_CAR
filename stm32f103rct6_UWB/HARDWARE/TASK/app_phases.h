#ifndef __APP_PHASES_H
#define __APP_PHASES_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 * ============================================================================
 * 文件名：app_phases.h
 * ============================================================================
 * 【文件功能】协作式调度 phase 入口定义
 * 【背景】
 *   为了让原本串在大循环里的控制链更清晰，系统被拆成多个固定阶段，每个阶段只
 *   负责一类明确工作。调度器只负责“什么时候调用”，而每个 phase 负责“这一段
 *   逻辑具体做什么”。
 *
 * 【phase 必须遵守的规则】
 *   1. 必须执行完就返回，不能长时间阻塞。
 *   2. 不能在 phase 内写死延时等待。
 *   3. 不能依赖无限循环留在 phase 内部。
 *
 * 【固定执行顺序】
 *   input -> estimate -> command -> decision -> control -> actuator -> telemetry
 *
 *   这个顺序不建议随意改动，因为它体现了当前控制链的数据流方向。
 * ============================================================================
 */

/* 初始化 phase 层共享上下文。 */
void app_phases_init(void);

/* 输入阶段：刷新 UWB、IMU、ADC、编码器、无线命令等原始输入。 */
void app_phase_input(uint32_t now_ms);

/* 估计阶段：根据最新输入更新融合后的位姿。 */
void app_phase_estimate(uint32_t now_ms);

/* 命令阶段：处理无线命令、急停、任务下发。 */
void app_phase_command(uint32_t now_ms);

/* 决策阶段：做安全判断、任务推进、当前目标更新。 */
void app_phase_decision(uint32_t now_ms);

/* 控制阶段：根据目标和当前位姿计算运动控制输出。 */
void app_phase_control(uint32_t now_ms);

/* 执行阶段：将控制指令下发给步进执行层，并刷新轮速闭环。 */
void app_phase_actuator(uint32_t now_ms);

/* 遥测阶段：把当前系统快照组织后上报给上位机。 */
void app_phase_telemetry(uint32_t now_ms);

#ifdef __cplusplus
}
#endif

#endif

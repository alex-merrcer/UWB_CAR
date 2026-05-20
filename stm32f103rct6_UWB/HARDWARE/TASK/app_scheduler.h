#ifndef __APP_SCHEDULER_H
#define __APP_SCHEDULER_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 * ============================================================================
 * 文件名：app_scheduler.h
 * ============================================================================
 * 【文件功能】协作式调度器接口定义
 * 【设计目标】
 *   这套调度器不引入 FreeRTOS，而是保留“主循环 + 固定 phase 顺序”的轻量模式。
 *   为了避免 phase 静态表里把“配置字段”和“运行统计字段”混在一起，本次将它们
 *   拆成三层：
 *   1. AppPhaseConfig_t   ：只描述 phase 的静态配置；
 *   2. AppPhaseRuntime_t  ：只记录 phase 的运行态与统计信息；
 *   3. AppPhaseSnapshot_t ：对外查询时使用的只读快照。
 *
 * 【这样拆分的好处】
 *   - phase 配置表更干净，不再出现一长串 0U。
 *   - 初始化时可以统一清零运行态，逻辑更清楚。
 *   - 遥测只拿快照，不直接依赖内部存储布局。
 * ============================================================================
 */

/* phase 回调函数类型。每次调度都会把当前毫秒时间传入。 */
typedef void (*AppPhaseFunc_t)(uint32_t now_ms);

/*
 * 【枚举】AppPhaseId_t
 * 【功能】定义 phase 的固定编号
 * 【说明】
 *   phase 的执行顺序和编号严格对应，后续如无必要不要随意调整顺序。
 */
typedef enum
{
    APP_PHASE_INPUT = 0,
    APP_PHASE_ESTIMATE,
    APP_PHASE_COMMAND,
    APP_PHASE_DECISION,
    APP_PHASE_CONTROL,
    APP_PHASE_ACTUATOR,
    APP_PHASE_TELEMETRY,
    APP_PHASE_COUNT
} AppPhaseId_t;

/*
 * 【结构体】AppPhaseConfig_t
 * 【功能】描述 phase 的静态配置
 * 【字段说明】
 *   name            phase 名称，用于日志、遥测和调试显示
 *   func            phase 回调函数
 *   period_ms       调度周期；0 表示每轮调度都执行
 *   budget_us       预算执行时间，仅用于诊断，不代表抢占
 *   default_enabled 默认是否启用该 phase
 */
typedef struct
{
    const char *name;
    AppPhaseFunc_t func;
    uint32_t period_ms;
    uint32_t budget_us;
    uint8_t default_enabled;
} AppPhaseConfig_t;

/*
 * 【结构体】AppPhaseRuntime_t
 * 【功能】记录 phase 的运行态和统计信息
 * 【字段说明】
 *   last_run_ms    上一次开始执行的毫秒时间
 *   last_cost_us   最近一次执行耗时
 *   max_cost_us    历史最大执行耗时
 *   run_count      实际执行次数
 *   skip_count     因未到周期而跳过的次数
 *   overrun_count  执行时间超出预算的次数
 *   enabled        当前是否启用
 */
typedef struct
{
    uint32_t last_run_ms;
    uint32_t last_cost_us;
    uint32_t max_cost_us;
    uint32_t run_count;
    uint32_t skip_count;
    uint32_t overrun_count;
    uint8_t enabled;
} AppPhaseRuntime_t;

/*
 * 【结构体】AppPhaseSnapshot_t
 * 【功能】对外导出的 phase 只读快照
 * 【说明】
 *   遥测等外部模块不需要知道内部到底是“配置表 + 运行态表”两张表，只需要通过
 *   snapshot 拿到当前完整状态即可。
 */
typedef struct
{
    AppPhaseId_t id;
    const char *name;
    uint32_t period_ms;
    uint32_t budget_us;
    uint8_t default_enabled;
    uint32_t last_run_ms;
    uint32_t last_cost_us;
    uint32_t max_cost_us;
    uint32_t run_count;
    uint32_t skip_count;
    uint32_t overrun_count;
    uint8_t enabled;
} AppPhaseSnapshot_t;

/*
 * 【宏】APP_PHASE_CFG
 * 【功能】生成一个“默认启用”的 phase 配置项
 * 【说明】
 *   当前工程所有 phase 默认都是启用的，因此用一个四参数宏即可避免在静态表里
 *   手写 default_enabled = 1U，也避免出现一堆统计字段 0U。
 */
#define APP_PHASE_CFG(phase_name, phase_func, period, budget) \
    { (phase_name), (phase_func), (period), (budget), 1U }

/* 初始化调度器和 phase 运行态。 */
void app_scheduler_init(void);

/* 执行一轮调度扫描。 */
void app_scheduler_run_once(uint32_t now_ms);

/* 返回当前 phase 数量。 */
uint32_t app_scheduler_get_phase_count(void);

/* 按 phase id 获取一个当前状态快照；成功返回 1，失败返回 0。 */
uint8_t app_scheduler_get_phase_snapshot(
    AppPhaseId_t id,
    AppPhaseSnapshot_t *snapshot);

/* 按 phase id 启用或禁用某个 phase。 */
void app_scheduler_set_phase_enabled(AppPhaseId_t id, uint8_t enabled);

#ifdef __cplusplus
}
#endif

#endif

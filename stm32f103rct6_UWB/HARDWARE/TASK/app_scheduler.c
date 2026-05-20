#include "app_scheduler.h"

#include "app_phases.h"
#include "stm32f10x.h"

/*
 * ============================================================================
 * 文件名：app_scheduler.c
 * ============================================================================
 * 【文件功能】协作式调度器实现
 * 【本次重构重点】
 *   旧版本只有一张 g_phases[] 表，配置项和运行统计项写在同一个结构体里，
 *   初始化时会出现一长串 0U，可读性较差。
 *
 *   新版本拆成两张表：
 *   1. g_phase_configs[]  ：静态配置，只描述“这个 phase 应该怎么调度”；
 *   2. g_phase_runtime[]  ：运行时状态，只描述“这个 phase 目前运行成什么样”。
 *
 * 【行为保持不变】
 *   - phase 顺序不变；
 *   - 调度周期判断不变；
 *   - TIM2 中断和各 phase 函数签名不变；
 *   - 仍然是主循环中的协作式调度，不引入 RTOS。
 * ============================================================================
 */

/*
 * 【函数】app_scheduler_micros
 * 【功能】获取微秒级计数，用于统计单个 phase 的执行耗时
 * 【说明】
 *   这里优先使用 Cortex-M3 的 DWT CYCCNT。
 *   如果当前环境不支持 DWT，返回值会退化为 0，但不影响调度器正常运行。
 */
static uint32_t app_scheduler_micros(void)
{
#if defined(DWT) && defined(CoreDebug_DEMCR_TRCENA_Msk) && defined(DWT_CTRL_CYCCNTENA_Msk)
    if ((DWT->CTRL & DWT_CTRL_CYCCNTENA_Msk) == 0U)
    {
        return 0U;
    }

    return DWT->CYCCNT / (SystemCoreClock / 1000000U);
#else
    return 0U;
#endif
}

/*
 * 【变量】g_phase_configs
 * 【功能】phase 静态配置表
 * 【说明】
 *   顺序必须与 AppPhaseId_t 枚举保持一致。
 */
static const AppPhaseConfig_t g_phase_configs[APP_PHASE_COUNT] = {
    APP_PHASE_CFG("input",     app_phase_input,     0U, 2000U),
    APP_PHASE_CFG("estimate",  app_phase_estimate,  0U, 1000U),
    APP_PHASE_CFG("command",   app_phase_command,   0U, 1000U),
    APP_PHASE_CFG("decision",  app_phase_decision,  0U, 1000U),
    APP_PHASE_CFG("control",   app_phase_control,   0U, 1000U),
    APP_PHASE_CFG("actuator",  app_phase_actuator,  0U, 1500U),
    APP_PHASE_CFG("telemetry", app_phase_telemetry, 0U, 3000U)
};

/* phase 运行态表，索引与 g_phase_configs / AppPhaseId_t 一一对应。 */
static AppPhaseRuntime_t g_phase_runtime[APP_PHASE_COUNT];

/*
 * 【编译期检查】
 * 【功能】确保配置表项数和枚举 APP_PHASE_COUNT 一致
 */
enum
{
    APP_PHASE_CONFIG_COUNT =
        (int)(sizeof(g_phase_configs) / sizeof(g_phase_configs[0]))
};

typedef char AppPhaseCountMustMatch[
    (APP_PHASE_CONFIG_COUNT == APP_PHASE_COUNT) ? 1 : -1];

/*
 * 【函数】app_scheduler_init
 * 【功能】初始化调度器运行态并初始化 phase 私有上下文
 * 【处理内容】
 *   1. 打开 DWT 计数器；
 *   2. 清零所有运行态统计；
 *   3. 用配置表中的 default_enabled 初始化 enabled；
 *   4. 初始化 phase 层共享上下文。
 */
void app_scheduler_init(void)
{
    uint32_t index;

#if defined(DWT) && defined(CoreDebug_DEMCR_TRCENA_Msk) && defined(DWT_CTRL_CYCCNTENA_Msk)
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0U;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
#endif

    for (index = 0U; index < (uint32_t)APP_PHASE_COUNT; ++index)
    {
        g_phase_runtime[index].last_run_ms = 0U;
        g_phase_runtime[index].last_cost_us = 0U;
        g_phase_runtime[index].max_cost_us = 0U;
        g_phase_runtime[index].run_count = 0U;
        g_phase_runtime[index].skip_count = 0U;
        g_phase_runtime[index].overrun_count = 0U;
        g_phase_runtime[index].enabled =
            g_phase_configs[index].default_enabled ? 1U : 0U;
    }

    app_phases_init();
}

/*
 * 【函数】app_scheduler_run_once
 * 【功能】执行一轮完整的 phase 调度扫描
 * 【参数】now_ms：当前系统毫秒时间
 * 【调度规则】
 *   - config 决定“是否到期、预算是多少、默认怎么运行”；
 *   - runtime 记录“本轮有没有执行、执行花了多久、累计统计如何”。
 */
void app_scheduler_run_once(uint32_t now_ms)
{
    uint32_t index;

    for (index = 0U; index < (uint32_t)APP_PHASE_COUNT; ++index)
    {
        const AppPhaseConfig_t *config = &g_phase_configs[index];
        AppPhaseRuntime_t *runtime = &g_phase_runtime[index];
        uint32_t start_us;
        uint32_t cost_us;
        uint8_t due = 0U;

        /* 被禁用或未绑定执行函数的 phase，本轮直接跳过。 */
        if ((runtime->enabled == 0U) || (config->func == 0))
        {
            continue;
        }

        /* 周期为 0 表示每一轮调度都执行一次。 */
        if (config->period_ms == 0U)
        {
            due = 1U;
        }
        else if ((now_ms - runtime->last_run_ms) >= config->period_ms)
        {
            due = 1U;
        }
        else
        {
            runtime->skip_count++;
        }

        if (due == 0U)
        {
            continue;
        }

        runtime->last_run_ms = now_ms;

        start_us = app_scheduler_micros();
        config->func(now_ms);
        cost_us = app_scheduler_micros() - start_us;

        runtime->last_cost_us = cost_us;
        if (cost_us > runtime->max_cost_us)
        {
            runtime->max_cost_us = cost_us;
        }

        if ((config->budget_us > 0U) && (cost_us > config->budget_us))
        {
            runtime->overrun_count++;
        }

        runtime->run_count++;
    }
}

/*
 * 【函数】app_scheduler_get_phase_count
 * 【功能】返回 phase 总数
 */
uint32_t app_scheduler_get_phase_count(void)
{
    return (uint32_t)APP_PHASE_COUNT;
}

/*
 * 【函数】app_scheduler_get_phase_snapshot
 * 【功能】按 phase id 获取一个对外只读快照
 * 【返回值】1=成功，0=参数非法
 */
uint8_t app_scheduler_get_phase_snapshot(
    AppPhaseId_t id,
    AppPhaseSnapshot_t *snapshot)
{
    const AppPhaseConfig_t *config;
    const AppPhaseRuntime_t *runtime;

    if ((snapshot == 0) || ((uint32_t)id >= (uint32_t)APP_PHASE_COUNT))
    {
        return 0U;
    }

    config = &g_phase_configs[(uint32_t)id];
    runtime = &g_phase_runtime[(uint32_t)id];

    snapshot->id = id;
    snapshot->name = config->name;
    snapshot->period_ms = config->period_ms;
    snapshot->budget_us = config->budget_us;
    snapshot->default_enabled = config->default_enabled;
    snapshot->last_run_ms = runtime->last_run_ms;
    snapshot->last_cost_us = runtime->last_cost_us;
    snapshot->max_cost_us = runtime->max_cost_us;
    snapshot->run_count = runtime->run_count;
    snapshot->skip_count = runtime->skip_count;
    snapshot->overrun_count = runtime->overrun_count;
    snapshot->enabled = runtime->enabled;

    return 1U;
}

/*
 * 【函数】app_scheduler_set_phase_enabled
 * 【功能】按 phase id 启用或禁用某个 phase
 */
void app_scheduler_set_phase_enabled(AppPhaseId_t id, uint8_t enabled)
{
    if ((uint32_t)id >= (uint32_t)APP_PHASE_COUNT)
    {
        return;
    }

    g_phase_runtime[(uint32_t)id].enabled = enabled ? 1U : 0U;
}

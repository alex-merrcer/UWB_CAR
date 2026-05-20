# UWB 小车伪 RTOS 化裸机升级为工程化协作式调度框架：Codex 改造方案

> 适用工程：`UWB_CAR-main/stm32f103rct6_UWB`  
> 目标：把当前“能跑的伪 RTOS 化裸机”升级成“更工程化的协作式调度框架”  
> 使用方式：把本文档作为 Codex 的改造说明，按阶段逐步让 Codex 修改代码，不建议一次性全量重构。  
> 核心原则：**不改成 FreeRTOS，不改动 TIM2 步进脉冲中断，不破坏现有 CAN / GY95 / 导航 / 步进电机 / 遥测功能。**

---

## 0. 一句话目标

当前小车代码已经不是普通裸机，而是：

```text
main.c 手写顺序调用
+ 各模块 process()
+ millis 周期判断
+ 中断处理 CAN/UART/TIM2
```

本次升级目标不是引入 RTOS，而是把它升级成：

```text
工程化 cooperative scheduler
+ 分阶段 phase 调度
+ 任务/阶段表
+ 固定数据流顺序
+ 执行时间统计
+ overrun 检测
+ main.c 简化
+ 阻塞点逐步消除
```

最终希望达到：

```text
main.c 只负责初始化和 scheduler_run_once()
业务流程集中在 app_phases.c
调度信息集中在 app_scheduler.c
每个 phase 都有名字、周期、预算、统计信息
调试时能知道哪个 phase 耗时过长
```

---

## 1. 当前小车代码的问题诊断

### 1.1 当前写法的优点

当前代码已经具备协作式调度的雏形：

```c
while (1)
{
    uint32_t now_ms = millis();

    uwb_can_process(now_ms);
    sensor_process(now_ms);
    pose_estimator_process(now_ms);
    encoder_feedback_process(now_ms);
    wireless_process(now_ms);

    // wireless command
    // safety
    // mission
    // navigator
    // stepper
    // telemetry
}
```

它的优点是：

```text
1. 数据流顺序很清楚。
2. 没有 RTOS 任务栈开销。
3. 共享数据大多是单线程顺序访问，不需要 mutex。
4. TIM2 中断负责 STEP 脉冲，硬实时边界清楚。
5. CAN/UART 中断负责接收，主循环负责解析，结构合理。
```

### 1.2 当前写法的不足

当前代码还不够工程化，主要问题是：

```text
1. main.c 职责太重：
   main.c 既是调度器，又负责无线命令处理、模式仲裁、遥测快照组装。

2. 没有统一任务/阶段表：
   哪些模块多久运行一次，需要到各模块内部查。

3. 周期管理分散：
   各 process 函数自己判断周期，main.c 看不出调度节奏。

4. 没有执行时间统计：
   不知道哪个模块最耗时，不知道最大 loop 延迟。

5. 没有 overrun 检测：
   如果某个模块执行超时，系统没有统一记录。

6. 存在潜在阻塞点：
   比如 ADC 多次采样 delay、软件 I2C、串口发送、异常帧解析等。

7. 业务仲裁和调度逻辑混在一起：
   手动控制、校准模式、自动导航、安全停车等逻辑散在 main.c。
```

---

## 2. 本次改造不做什么

非常重要：不要让 Codex 过度重构。

### 2.1 不上 FreeRTOS

不做：

```c
xTaskCreate(...)
vTaskStartScheduler()
vTaskDelay(...)
```

原因：

```text
当前项目是强顺序控制流水线，不需要真正多任务抢占。
上 RTOS 会引入 mutex、queue、任务栈、优先级、共享数据一致性问题。
```

### 2.2 不改 TIM2 步进电机中断

不改：

```c
void TIM2_IRQHandler(void)
{
    ...
    stepper_axis_tick(...);
}
```

原因：

```text
步进电机 STEP 脉冲是硬实时部分，继续由 TIM2 10kHz 中断负责。
scheduler 只更新目标速度，不直接翻转 STEP GPIO。
```

### 2.3 不改 CAN / UART / GY95 / TMC2209 协议

不改这些协议格式：

```text
CAN 0x100 / 0x101
wireless command protocol
telemetry protocol
GY95 I2C register
TMC2209 STEP/DIR 底层驱动
```

本次只改“软件组织方式”，不改“硬件协议行为”。

### 2.4 不动 LEGACY

不要让 Codex 修改：

```text
stm32f103rct6_UWB/LEGACY/
```

这个目录是历史代码，不是当前主线。

---

## 3. 目标架构设计

### 3.1 推荐采用“分阶段 cooperative scheduler”

不要直接做普通任务表乱序调度，因为小车控制链路有强顺序：

```text
输入
→ 位姿估计
→ 命令处理
→ 安全与任务状态
→ 导航控制
→ 电机执行
→ 遥测输出
```

推荐目标结构：

```c
int main(void)
{
    system_init();
    app_init();

    while (1)
    {
        app_scheduler_run_once(millis());
    }
}
```

调度器内部按固定 phase 顺序运行：

```text
PHASE_INPUT
    uwb_can_process
    sensor_process
    encoder_feedback_process
    wireless_process

PHASE_ESTIMATION
    pose_estimator_process

PHASE_COMMAND
    wireless_fetch_command
    emergency stop / route command / manual command

PHASE_DECISION
    safety_manager_process
    mission_manager_process

PHASE_CONTROL
    manual override / calibration / navigator_process / navigator_stop

PHASE_ACTUATOR
    stepper_apply_motion
    stepper_process

PHASE_TELEMETRY
    telemetry_process
```

### 3.2 为什么是 phase，而不是普通 task

普通 task table 可能是：

```text
sensor 20ms
pose 20ms
nav 20ms
motor 20ms
telemetry 120ms
```

但这样可能出现：

```text
nav 到期了，pose 还没更新；
telemetry 到期了，safety 状态还是旧的；
motor 到期了，navigator setpoint 还没刷新。
```

所以小车更适合：

```text
固定顺序 phase
+ 每个 phase 内部或 scheduler 层控制周期
```

本质是：

```text
不是追求“任务独立并发”
而是追求“控制流水线顺序确定”
```

---

## 4. 推荐新增文件

建议新增 4 个文件：

```text
HARDWARE/TASK/app_scheduler.h
HARDWARE/TASK/app_scheduler.c

HARDWARE/TASK/app_phases.h
HARDWARE/TASK/app_phases.c
```

可选后续新增：

```text
HARDWARE/TASK/app_runtime.h
HARDWARE/TASK/app_runtime.c
```

其中：

```text
app_scheduler.*
    只负责调度框架、phase 表、执行时间统计、overrun 检测。

app_phases.*
    负责把原 main.c 里的业务流程拆成 phase 函数。

main.c
    只保留初始化和 app_scheduler_run_once()。
```

---

## 5. app_scheduler 设计

### 5.1 app_scheduler.h 建议内容

```c
#ifndef APP_SCHEDULER_H
#define APP_SCHEDULER_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef void (*AppPhaseFunc_t)(uint32_t now_ms);

typedef struct
{
    const char *name;
    AppPhaseFunc_t func;

    /*
     * period_ms = 0 表示每轮主循环都执行。
     * period_ms > 0 表示至少间隔 period_ms 执行一次。
     */
    uint32_t period_ms;

    /*
     * budget_us = 0 表示不检查预算。
     * budget_us > 0 表示该 phase 推荐最大执行时间。
     */
    uint32_t budget_us;

    uint32_t last_run_ms;
    uint32_t last_cost_us;
    uint32_t max_cost_us;
    uint32_t run_count;
    uint32_t skip_count;
    uint32_t overrun_count;

    uint8_t enabled;
} AppPhase_t;

void app_scheduler_init(void);
void app_scheduler_run_once(uint32_t now_ms);

uint32_t app_scheduler_get_phase_count(void);
const AppPhase_t *app_scheduler_get_phase(uint32_t index);

void app_scheduler_set_phase_enabled(const char *name, uint8_t enabled);

#ifdef __cplusplus
}
#endif

#endif
```

### 5.2 app_scheduler.c 核心逻辑

```c
#include "app_scheduler.h"
#include "app_phases.h"
#include "stm32f10x.h"
#include <string.h>

static uint32_t app_scheduler_micros(void)
{
#if defined(DWT) && defined(CoreDebug_DEMCR_TRCENA_Msk)
    return DWT->CYCCNT / (SystemCoreClock / 1000000U);
#else
    return 0U;
#endif
}

static AppPhase_t g_phases[] =
{
    { "input",     app_phase_input,     0U,   2000U, 0U, 0U, 0U, 0U, 0U, 0U, 1U },
    { "estimate",  app_phase_estimate,  0U,   1000U, 0U, 0U, 0U, 0U, 0U, 0U, 1U },
    { "command",   app_phase_command,   0U,   1000U, 0U, 0U, 0U, 0U, 0U, 0U, 1U },
    { "decision",  app_phase_decision,  0U,   1000U, 0U, 0U, 0U, 0U, 0U, 0U, 1U },
    { "control",   app_phase_control,   0U,   1000U, 0U, 0U, 0U, 0U, 0U, 0U, 1U },
    { "actuator",  app_phase_actuator,  0U,   1500U, 0U, 0U, 0U, 0U, 0U, 0U, 1U },
    { "telemetry", app_phase_telemetry, 0U,   3000U, 0U, 0U, 0U, 0U, 0U, 0U, 1U },
};

#define APP_PHASE_COUNT  (sizeof(g_phases) / sizeof(g_phases[0]))

void app_scheduler_init(void)
{
    uint32_t i;

#if defined(DWT) && defined(CoreDebug_DEMCR_TRCENA_Msk)
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0U;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
#endif

    for (i = 0U; i < APP_PHASE_COUNT; i++)
    {
        g_phases[i].last_run_ms = 0U;
        g_phases[i].last_cost_us = 0U;
        g_phases[i].max_cost_us = 0U;
        g_phases[i].run_count = 0U;
        g_phases[i].skip_count = 0U;
        g_phases[i].overrun_count = 0U;
    }

    app_phases_init();
}

void app_scheduler_run_once(uint32_t now_ms)
{
    uint32_t i;

    for (i = 0U; i < APP_PHASE_COUNT; i++)
    {
        AppPhase_t *phase = &g_phases[i];
        uint32_t start_us;
        uint32_t cost_us;
        uint8_t due = 0U;

        if ((phase->enabled == 0U) || (phase->func == 0))
        {
            continue;
        }

        if (phase->period_ms == 0U)
        {
            due = 1U;
        }
        else if ((now_ms - phase->last_run_ms) >= phase->period_ms)
        {
            due = 1U;
        }
        else
        {
            phase->skip_count++;
        }

        if (due == 0U)
        {
            continue;
        }

        phase->last_run_ms = now_ms;

        start_us = app_scheduler_micros();
        phase->func(now_ms);
        cost_us = app_scheduler_micros() - start_us;

        phase->last_cost_us = cost_us;
        if (cost_us > phase->max_cost_us)
        {
            phase->max_cost_us = cost_us;
        }

        if ((phase->budget_us > 0U) && (cost_us > phase->budget_us))
        {
            phase->overrun_count++;
        }

        phase->run_count++;
    }
}

uint32_t app_scheduler_get_phase_count(void)
{
    return APP_PHASE_COUNT;
}

const AppPhase_t *app_scheduler_get_phase(uint32_t index)
{
    if (index >= APP_PHASE_COUNT)
    {
        return 0;
    }

    return &g_phases[index];
}

void app_scheduler_set_phase_enabled(const char *name, uint8_t enabled)
{
    uint32_t i;

    if (name == 0)
    {
        return;
    }

    for (i = 0U; i < APP_PHASE_COUNT; i++)
    {
        if (strcmp(g_phases[i].name, name) == 0)
        {
            g_phases[i].enabled = enabled ? 1U : 0U;
            return;
        }
    }
}
```

### 5.3 注意事项

上面的 `period_ms` 先全部设成 `0`，表示每轮都调用。原因是：

```text
当前各模块内部已经有自己的周期判断。
第一阶段改造不要同时改两套周期，否则容易改变行为。
```

后续稳定后，可以逐步把周期上移到 scheduler：

```text
telemetry 120ms
encoder 20ms
sensor 20/50ms
pose 20ms
```

但第一版建议只做结构升级，不改变运行节奏。

---

## 6. app_phases 设计

### 6.1 app_phases.h

```c
#ifndef APP_PHASES_H
#define APP_PHASES_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

void app_phases_init(void);

void app_phase_input(uint32_t now_ms);
void app_phase_estimate(uint32_t now_ms);
void app_phase_command(uint32_t now_ms);
void app_phase_decision(uint32_t now_ms);
void app_phase_control(uint32_t now_ms);
void app_phase_actuator(uint32_t now_ms);
void app_phase_telemetry(uint32_t now_ms);

#ifdef __cplusplus
}
#endif

#endif
```

### 6.2 app_phases.c 的职责

把 `main.c` 原来 while(1) 里面的业务逻辑搬到这里。

建议内部保留一些静态上下文：

```c
#include "app_phases.h"

#include "uwb_can.h"
#include "sensor_data.h"
#include "pose_estimator.h"
#include "encoder_feedback.h"
#include "wireless.h"
#include "safety_manager.h"
#include "mission_manager.h"
#include "navigator.h"
#include "stepper.h"
#include "telemetry.h"

static UwbPose g_phase_uwb_pose;
static Waypoint g_phase_active_target;
static uint8_t g_phase_target_valid;
static MotorSetpoint g_phase_manual_setpoint;
static uint8_t g_phase_manual_active;
```

### 6.3 input phase

```c
void app_phase_input(uint32_t now_ms)
{
    uwb_can_process(now_ms);
    sensor_process(now_ms);
    encoder_feedback_process(now_ms);
    wireless_process(now_ms);
}
```

作用：

```text
刷新所有输入数据：
UWB、GY95/ADC、编码器、无线串口。
```

### 6.4 estimate phase

```c
void app_phase_estimate(uint32_t now_ms)
{
    pose_estimator_process(now_ms);
}
```

作用：

```text
根据最新 UWB 和 GY95 数据更新小车位姿。
```

### 6.5 command phase

把 main.c 中的无线命令处理移进这里。

伪代码：

```c
void app_phase_command(uint32_t now_ms)
{
    NavCommand command;

    (void)now_ms;

    while (wireless_fetch_command(&command))
    {
        if (command.type == NAV_CMD_EMERGENCY_STOP)
        {
            safety_manager_trigger_estop();
            mission_manager_apply_command(&command);
            navigator_stop();
            stepper_emergency_stop();
        }
        else
        {
            if (!telemetry_is_calibration_mode())
            {
                safety_manager_clear_estop();
                mission_manager_apply_command(&command);
            }
        }
    }
}
```

作用：

```text
处理外部命令：
目标点、多点路线、暂停、恢复、急停。
```

注意：

```text
这里不要做复杂导航计算，只处理命令分发。
```

### 6.6 decision phase

```c
void app_phase_decision(uint32_t now_ms)
{
    const PoseEstimate *pose;
    const EncoderFeedback_t *encoder_feedback;
    const StepperStatus_t *stepper_status;
    uint8_t route_active;
    uint8_t calibration_mode;

    pose = pose_estimator_get_pose();
    encoder_feedback = encoder_feedback_get();
    stepper_status = stepper_get_status();
    calibration_mode = telemetry_is_calibration_mode();

    uwb_can_get_pose(&g_phase_uwb_pose);

    route_active = mission_manager_has_active_route();

    safety_manager_process(
        now_ms,
        &g_phase_uwb_pose,
        pose,
        encoder_feedback,
        stepper_status,
        (uint8_t)(route_active && !calibration_mode)
    );

    mission_manager_process(
        now_ms,
        pose,
        (uint8_t)(safety_manager_should_stop() || calibration_mode),
        safety_manager_has_fault()
    );

    g_phase_target_valid =
        mission_manager_get_active_target(&g_phase_active_target);
}
```

作用：

```text
统一处理：
安全状态
任务状态机
当前目标点
```

### 6.7 control phase

```c
void app_phase_control(uint32_t now_ms)
{
    const PoseEstimate *pose;
    const NavigatorStatus *navigator_status;

    pose = pose_estimator_get_pose();

    g_phase_manual_active =
        telemetry_get_manual_override(now_ms, &g_phase_manual_setpoint);

    if (g_phase_manual_active)
    {
        navigator_stop();
        return;
    }

    if (telemetry_is_calibration_mode())
    {
        navigator_stop();
        return;
    }

    if ((g_phase_target_valid != 0U) && !safety_manager_should_stop())
    {
        navigator_process(now_ms, pose, &g_phase_active_target, 1U);
    }
    else
    {
        navigator_stop();
    }

    navigator_status = navigator_get_status();
    mission_manager_update_nav_mode(navigator_status->rotating_only);
}
```

作用：

```text
决定当前到底是：
手动控制
校准模式
自动导航
安全停止
空闲停止
```

### 6.8 actuator phase

```c
void app_phase_actuator(uint32_t now_ms)
{
    MotorSetpoint stop_command;
    const MotorSetpoint *setpoint;
    const EncoderFeedback_t *encoder_feedback;

    encoder_feedback = encoder_feedback_get();

    if (g_phase_manual_active)
    {
        stepper_apply_motion(&g_phase_manual_setpoint);
    }
    else if (telemetry_is_calibration_mode())
    {
        stepper_stop();
    }
    else if (safety_manager_should_stop())
    {
        stop_command.linear_mps = 0.0f;
        stop_command.angular_rps = 0.0f;
        stepper_apply_motion(&stop_command);
    }
    else
    {
        setpoint = navigator_get_setpoint();
        stepper_apply_motion(setpoint);
    }

    stepper_process(now_ms, encoder_feedback);
}
```

作用：

```text
把控制层输出真正写到 stepper 模块。
```

注意：

```text
TIM2 中断仍然负责 STEP 脉冲。
这里不是直接输出脉冲，只是更新目标速度。
```

### 6.9 telemetry phase

```c
void app_phase_telemetry(uint32_t now_ms)
{
    TelemetrySnapshot_t snapshot;

    snapshot.pose = pose_estimator_get_pose();
    snapshot.uwb_pose = &g_phase_uwb_pose;
    snapshot.route = mission_manager_get_route();
    snapshot.safety_status = safety_manager_get_status();
    snapshot.navigator_status = navigator_get_status();
    snapshot.encoder_feedback = encoder_feedback_get();
    snapshot.nav_state = mission_manager_get_state();
    snapshot.target_valid = g_phase_target_valid;
    snapshot.active_target = g_phase_active_target;

    telemetry_process(now_ms, &snapshot);
}
```

作用：

```text
统一组装遥测快照并发送。
```

---

## 7. main.c 改造目标

### 7.1 改造前

`main.c` 现在大概是：

```c
while (1)
{
    uint32_t now_ms = millis();

    uwb_can_process(now_ms);
    sensor_process(now_ms);
    pose_estimator_process(now_ms);
    encoder_feedback_process(now_ms);
    wireless_process(now_ms);

    // 大量命令处理、安全判断、任务管理、导航、电机、遥测
}
```

### 7.2 改造后

目标：

```c
#include "app_scheduler.h"

int main(void)
{
    SystemCoreClockUpdate();
    delay_init();
    NVIC_PriorityGroupConfig(NVIC_PriorityGroup_4);

    app_config_init();
    Adc_Init();
    I2C_GY95_GPIO_Config();
    Gy_Init();
    usart2_init(115200);
    uart4_init(115200);
    board_init();

    uwb_can_init();
    wireless_init();
    sensor_data_init();
    pose_estimator_init();
    telemetry_init();
    encoder_feedback_init();
    mission_manager_init();
    navigator_init();
    safety_manager_init();
    stepper_init();
    stepper_enable();

    app_scheduler_init();

    while (1)
    {
        app_scheduler_run_once(millis());
    }
}
```

目标效果：

```text
main.c 只负责：
1. 初始化硬件
2. 初始化应用模块
3. 初始化 scheduler
4. 运行 scheduler

不再承载复杂业务仲裁。
```

---

## 8. Codex 分阶段执行方案

不要一次性让 Codex 完成全部改造。建议分 6 阶段。

---

# 阶段 1：新增 app_scheduler.*，但暂时不接入 main.c

## 目标

只新增调度器文件，保证工程能编译。

## Codex Prompt

```text
请在 stm32f103rct6_UWB 当前主线工程中新增 HARDWARE/TASK/app_scheduler.h 和 HARDWARE/TASK/app_scheduler.c。

要求：
1. 不修改 USER/main.c 的运行逻辑。
2. 不修改 LEGACY 目录。
3. app_scheduler.h 定义 AppPhaseFunc_t 和 AppPhase_t。
4. AppPhase_t 字段包括：name、func、period_ms、budget_us、last_run_ms、last_cost_us、max_cost_us、run_count、skip_count、overrun_count、enabled。
5. app_scheduler.c 实现 app_scheduler_init、app_scheduler_run_once、app_scheduler_get_phase_count、app_scheduler_get_phase、app_scheduler_set_phase_enabled。
6. 支持 period_ms=0 表示每轮运行。
7. 支持通过 DWT->CYCCNT 统计 phase 执行时间，如果当前编译环境不支持 DWT，则 cost_us 可以为 0，但不能影响编译。
8. 这一阶段先不要把 scheduler 接入 main.c，只保证新文件独立可编译。
```

## 验收标准

```text
1. Keil 工程加入 app_scheduler.c 后能编译。
2. 没有修改原 main.c 行为。
3. 没有链接错误。
4. 没有使用 malloc。
5. 没有引入 FreeRTOS。
```

---

# 阶段 2：新增 app_phases.*，把 main.c 的业务逻辑复制到 phase 函数

## 目标

创建 phase 函数，但暂时不替换 main.c。

## Codex Prompt

```text
请新增 HARDWARE/TASK/app_phases.h 和 HARDWARE/TASK/app_phases.c，用于承载小车主循环的分阶段业务逻辑。

要求：
1. 不修改 LEGACY。
2. 不修改 TIM2_IRQHandler。
3. 不改变原有 CAN、wireless、telemetry、GY95、stepper 协议。
4. app_phases.h 声明：
   app_phases_init
   app_phase_input
   app_phase_estimate
   app_phase_command
   app_phase_decision
   app_phase_control
   app_phase_actuator
   app_phase_telemetry
5. app_phases.c 内部通过 static 变量保存 phase 间需要共享的临时上下文，例如 UwbPose、active target、manual override。
6. 请把 USER/main.c 当前 while(1) 里的逻辑按以下阶段搬运到对应 phase：
   input：uwb_can_process、sensor_process、encoder_feedback_process、wireless_process
   estimate：pose_estimator_process
   command：wireless_fetch_command 和命令处理
   decision：safety_manager_process、mission_manager_process、active target 更新
   control：手动模式、校准模式、自动导航、navigator_process/navigator_stop
   actuator：stepper_apply_motion、stepper_stop、stepper_process
   telemetry：组装 TelemetrySnapshot_t 并调用 telemetry_process
7. 这一阶段先不要删除 main.c 原 while(1) 逻辑，只新增 phase 实现，保证可编译。
8. 如果遇到函数名或结构体字段不确定，请以当前工程已有定义为准，不要发明新协议。
```

## 验收标准

```text
1. app_phases.c 能编译。
2. 没有改变当前 main.c 行为。
3. phase 函数能访问现有模块接口。
4. 不新增全局外部变量污染其他模块。
```

---

# 阶段 3：把 main.c 切换到 scheduler

## 目标

main.c 不再手写主循环，而是调用 scheduler。

## Codex Prompt

```text
请将 USER/main.c 的 while(1) 主循环替换为 app_scheduler_run_once(millis())。

要求：
1. 保留 main.c 中现有初始化顺序，除非存在明确编译错误。
2. 在所有模块初始化完成后调用 app_scheduler_init()。
3. while(1) 中只保留：
   app_scheduler_run_once(millis());
4. 删除或移除 main.c 中原来的无线命令处理、安全判断、导航控制、stepper、telemetry 等业务逻辑，确保这些逻辑已经由 app_phases.c 承接。
5. 不改 TIM2_IRQHandler。
6. 不引入 FreeRTOS。
7. 不改 LEGACY。
8. 编译通过后，请检查 main.c 是否只负责初始化和 scheduler 运行。
```

## 验收标准

```text
1. Keil 编译通过。
2. main.c 明显变短。
3. 小车功能行为理论上不变。
4. CAN 接收、GY95、无线命令、导航、stepper、telemetry 都仍然由 phase 调用。
5. TIM2 STEP 输出逻辑未改变。
```

---

# 阶段 4：增加 scheduler 统计信息输出接口

## 目标

能通过 telemetry 或调试命令查看 phase 执行时间。

## Codex Prompt

```text
请为 app_scheduler 增加 phase 运行统计读取能力，并在 telemetry 中提供一种低侵入方式输出或查询。

要求：
1. 保留 app_scheduler_get_phase_count 和 app_scheduler_get_phase。
2. 不破坏现有 telemetry 协议。如果现有协议不方便扩展，可以先只提供 C 接口，不强行改变上位机协议。
3. 如果 telemetry 支持文本调试命令，请新增一个类似 "SCHED?" 或 "PROF?" 的命令，返回每个 phase 的：
   name
   last_cost_us
   max_cost_us
   run_count
   overrun_count
4. 如果当前 telemetry 不适合新增命令，请只在代码中保留接口，并在注释里说明后续如何接入。
5. 不要在每轮主循环都打印 scheduler 信息，避免串口阻塞。
```

## 验收标准

```text
1. 编译通过。
2. scheduler 统计不会主动刷屏。
3. 需要时能查询或读取 phase 统计。
4. 不影响原有 telemetry 周期上报。
```

---

# 阶段 5：逐步消除明显阻塞点

## 目标

减少协作式调度中最危险的阻塞。

优先检查：

```text
1. ADC 多次采样 delay。
2. 软件 I2C 是否一次执行过久。
3. telemetry 串口发送是否阻塞过久。
4. wireless/telemetry 解析是否可能 while 卡死。
```

第一优先级建议改 ADC。

## Codex Prompt

```text
请检查 sensor_data.c、adc.c 以及相关调用，找出是否存在一次 process 中多次 ADC 采样并 delay_ms 的阻塞逻辑。

如果存在，请把 ADC 平均采样改成非阻塞状态机：

要求：
1. 每次 sensor_process 到期时最多采样一次 ADC。
2. 使用 static sum 和 count 累积多次采样。
3. count 达到目标次数后再更新 gas_adc_value。
4. 不在 sensor_process 中使用 delay_ms。
5. 保持原有对外接口不变，例如 sensor_data_get 返回的字段不变。
6. 不影响 GY95 yaw 的读取逻辑。
```

## 验收标准

```text
1. sensor_process 不再一次性阻塞几十毫秒。
2. ADC 平均值仍然存在。
3. 对上层 sensor_data_get 接口无影响。
4. scheduler phase max_cost_us 明显降低。
```

---

# 阶段 6：整理注释和架构说明

## 目标

让代码本身能解释为什么这么设计。

## Codex Prompt

```text
请为 app_scheduler.c、app_phases.c 和 main.c 增加必要注释，说明当前架构是 cooperative scheduler，而不是 FreeRTOS。

注释要求：
1. 说明每个 phase 必须 run-to-completion，不能阻塞，不能写死循环。
2. 说明 TIM2 中断负责硬实时 STEP 输出，scheduler 只更新目标速度。
3. 说明 phase 顺序不能随意调整：
   input -> estimate -> command -> decision -> control -> actuator -> telemetry
4. 说明 period_ms=0 的含义。
5. 说明 budget_us 和 overrun_count 用于调试，不用于抢占。
6. 注释简洁清晰，不要写大段无用说明。
```

## 验收标准

```text
1. 新人读 app_scheduler.c 能知道这是协作式调度。
2. 新人读 app_phases.c 能知道每个 phase 的职责。
3. main.c 清晰、简短。
```

---

## 9. 推荐最终目录结构

改造后建议结构：

```text
stm32f103rct6_UWB
├── USER
│   └── main.c
│
├── HARDWARE
│   ├── TASK
│   │   ├── app_config.c/.h
│   │   ├── app_scheduler.c/.h        新增
│   │   ├── app_phases.c/.h           新增
│   │   ├── sensor_data.c/.h
│   │   ├── pose_estimator.c/.h
│   │   ├── mission_manager.c/.h
│   │   ├── navigator.c/.h
│   │   ├── safety_manager.c/.h
│   │   ├── encoder_feedback.c/.h
│   │   ├── telemetry.c/.h
│   │   └── pid_controller.c/.h
│   │
│   ├── CAN
│   ├── GY95T
│   ├── STEPPER
│   ├── WIRELESS
│   └── ADC
```

---

## 10. 改造后的运行流程

目标运行流程：

```text
main.c
  |
  | 初始化所有硬件和模块
  v
app_scheduler_init()
  |
  | 初始化 phase 上下文
  | 初始化 DWT 计时
  v
while(1)
  |
  v
app_scheduler_run_once(now_ms)
  |
  +-- input phase
  |     uwb_can_process
  |     sensor_process
  |     encoder_feedback_process
  |     wireless_process
  |
  +-- estimate phase
  |     pose_estimator_process
  |
  +-- command phase
  |     wireless_fetch_command
  |     mission_manager_apply_command
  |     emergency stop
  |
  +-- decision phase
  |     safety_manager_process
  |     mission_manager_process
  |
  +-- control phase
  |     manual / calibration / auto navigation
  |     navigator_process
  |
  +-- actuator phase
  |     stepper_apply_motion
  |     stepper_process
  |
  +-- telemetry phase
        telemetry_process
```

中断仍然保持：

```text
SysTick
    millis 时间基准

CAN RX IRQ
    接收 CAN 帧

USART IRQ
    接收无线/遥测字节

TIM2 IRQ
    输出 STEP 脉冲

TIM3/TIM4
    编码器硬件计数
```

---

## 11. 验收测试清单

### 11.1 编译检查

```text
[ ] Keil 工程加入 app_scheduler.c
[ ] Keil 工程加入 app_phases.c
[ ] 编译无 error
[ ] 尽量无 warning
[ ] 未引入 FreeRTOS API
[ ] 未修改 LEGACY
```

### 11.2 功能回归

```text
[ ] 上电后 telemetry 正常输出
[ ] GY95 yaw 正常更新
[ ] UWB CAN 0x100 / 0x101 正常解析
[ ] pose.x / pose.y / pose.yaw 正常更新
[ ] 单目标点导航正常
[ ] 多点路线巡航正常
[ ] 急停命令立即生效
[ ] 定位丢失后停车
[ ] GY95 yaw 无效后停车
[ ] 编码器反馈正常
[ ] 堵转检测仍然有效
[ ] 手动控制仍然有效
[ ] 校准模式仍然有效
```

### 11.3 调度性能检查

```text
[ ] input phase max_cost_us 合理
[ ] estimate phase max_cost_us 合理
[ ] command phase 不会长期阻塞
[ ] decision phase 不会长期阻塞
[ ] control phase 不会长期阻塞
[ ] actuator phase 不影响 TIM2 STEP
[ ] telemetry phase 不会因串口发送导致大面积 overrun
[ ] overrun_count 正常情况下不持续增长
```

### 11.4 安全检查

```text
[ ] TIM2_IRQHandler 未被修改
[ ] stepper_enable / disable 行为未变
[ ] stepper_emergency_stop 行为未变
[ ] safety_manager_should_stop 能覆盖 actuator phase
[ ] mission_manager 在 fault 状态下不继续发目标
```

---

## 12. 代码评审重点

改完后人工重点检查这些地方：

### 12.1 main.c 是否足够干净

目标：

```text
main.c 只做初始化和 scheduler_run_once。
```

如果 main.c 里还保留大量导航、安全、遥测组装代码，说明拆分不彻底。

### 12.2 phase 顺序是否正确

必须是：

```text
input
estimate
command
decision
control
actuator
telemetry
```

不要让 Codex 把 telemetry 放到 control 前面，也不要让 actuator 早于 safety。

### 12.3 command phase 是否保留急停优先级

急停必须优先：

```text
一旦收到 emergency stop：
    safety_manager_trigger_estop
    mission_manager_apply_command
    navigator_stop
    stepper_emergency_stop
```

不要只设置状态，必须立即让 stepper 停止。

### 12.4 actuator phase 是否最终统一出口

所有模式最终都要在 actuator phase 里处理电机输出：

```text
manual override
calibration stop
safety stop
navigator setpoint
stepper_process
```

不要让多个 phase 同时直接改 stepper 目标，避免控制来源混乱。

### 12.5 scheduler 是否没有抢占假象

协作式调度器不会抢占任务。

如果某个 phase 卡住，其他 phase 还是会卡住。

所以注释要明确：

```text
phase 必须短执行、快速返回、不能 delay、不能 while 等待。
```

---

## 13. 可能遇到的问题和解决方案

### 问题 1：DWT 计时在 Keil 下编译不过

解决：

```text
先关闭 DWT 统计，app_scheduler_micros 返回 0。
等主框架稳定后再恢复 DWT。
```

Codex 修复 prompt：

```text
当前 app_scheduler.c 中 DWT 相关宏导致编译错误。请将 app_scheduler_micros 改成兼容 STM32F10x 标准库的写法。如果无法保证 DWT 可用，则用条件编译关闭执行时间统计，返回 0，不影响 scheduler 正常运行。
```

### 问题 2：app_phases.c 缺少某些头文件

解决：

```text
根据编译错误补 include，不要改结构体定义。
```

Codex 修复 prompt：

```text
请根据当前编译错误，为 app_phases.c 补齐必要的头文件引用，不要重复定义已有结构体，不要修改协议字段。
```

### 问题 3：原 main.c 里的局部变量被迁移后作用域不对

解决：

```text
把 phase 间共享的临时数据放到 app_phases.c static 变量。
```

例如：

```c
static UwbPose g_phase_uwb_pose;
static Waypoint g_phase_active_target;
static uint8_t g_phase_target_valid;
static MotorSetpoint g_phase_manual_setpoint;
static uint8_t g_phase_manual_active;
```

### 问题 4：telemetry snapshot 结构字段不匹配

解决：

```text
以 telemetry.h 当前定义为准。
不要凭空添加字段。
必要时只组装已有字段。
```

Codex 修复 prompt：

```text
请根据 telemetry.h 中 TelemetrySnapshot_t 的真实定义修正 app_phase_telemetry，不要添加不存在的字段，不要修改 telemetry 协议。
```

### 问题 5：改完后小车不动

排查顺序：

```text
1. app_scheduler_run_once 是否被调用
2. app_phase_input 是否被调用
3. wireless command 是否被处理
4. mission_manager 是否有 active target
5. safety_manager_should_stop 是否一直为 true
6. navigator_process 是否输出 setpoint
7. actuator phase 是否调用 stepper_apply_motion
8. stepper_process 是否被调用
9. TIM2 IRQ 是否仍然运行
```

---

## 14. 最终简历/面试表述

改造后可以这样写：

```text
对 UWB 小车主控软件进行工程化重构，将原有手写 superloop 升级为裸机协作式调度框架。按照 input、estimation、command、decision、control、actuator、telemetry 划分控制流水线，设计 phase table 管理阶段函数、执行周期、运行状态和 overrun 统计；保留 TIM2 定时器中断负责步进电机 STEP 硬实时输出，主循环只负责目标速度更新和状态机调度。通过该重构提升了 main.c 可读性、模块边界清晰度和运行时可观测性，同时避免了在 STM32F103 上引入 RTOS 带来的任务栈、互斥锁和共享数据一致性成本。
```

面试回答：

```text
这个小车项目没有直接上 FreeRTOS，因为它本质上是强顺序控制流水线，不是多事件并发系统。UWB/GY95/编码器输入之后，需要按固定顺序完成位姿估计、安全判断、任务状态机、导航控制和电机输出。真正硬实时的 STEP 脉冲已经由 TIM2 10kHz 中断保证，因此主循环更适合使用裸机协作式调度。

我后续把原来的手写 while(1) 调用升级成工程化 cooperative scheduler，按 input、estimate、command、decision、control、actuator、telemetry 分阶段调度，并增加 phase 执行时间统计和 overrun 检测。这样既保留了裸机资源占用低、数据流确定的优点，也让系统具备类似 RTOS 的模块化和可观测性。
```

---

## 15. 给 Codex 的总控 Prompt

如果你想先让 Codex 全局理解目标，可以先发这个：

```text
你现在要改造 stm32f103rct6_UWB 小车主控工程。当前工程不是 FreeRTOS，而是裸机 while(1) 顺序调用多个 process 函数的伪 RTOS 化写法。目标不是引入 FreeRTOS，而是升级成更工程化的 cooperative scheduler。

请遵守：
1. 不修改 LEGACY 目录。
2. 不引入 FreeRTOS。
3. 不修改 TIM2_IRQHandler 的 STEP 脉冲输出逻辑。
4. 不修改 CAN 0x100/0x101、wireless、telemetry、GY95、TMC2209 的协议行为。
5. 保留现有功能行为。
6. 新增 app_scheduler.c/h 负责 phase table、周期、运行统计、overrun。
7. 新增 app_phases.c/h 负责把 main.c 原来的主循环业务拆成 input、estimate、command、decision、control、actuator、telemetry 七个 phase。
8. main.c 最终只保留初始化和 app_scheduler_run_once(millis())。
9. 每个 phase 必须 run-to-completion，不能阻塞，不能 delay，不能写死循环。
10. 分阶段提交，每阶段都要保证可编译。
```

---

## 16. 推荐提交顺序

建议 Git 提交分成：

```text
commit 1:
    add cooperative scheduler skeleton

commit 2:
    add app phases wrappers

commit 3:
    switch main loop to app_scheduler_run_once

commit 4:
    expose scheduler profiling stats

commit 5:
    make ADC sampling non-blocking

commit 6:
    add architecture comments and cleanup
```

不要让 Codex 一次性提交所有改动。

---

## 17. 最终评价标准

这次重构成功的标志不是“看起来像 RTOS”，而是：

```text
1. main.c 更短。
2. 控制流水线更清楚。
3. phase 职责更明确。
4. 不改变硬件实时边界。
5. 不引入 RTOS 复杂度。
6. 能统计每个 phase 的耗时。
7. 能发现 overrun。
8. 潜在阻塞点减少。
9. 后续维护者更容易理解和扩展。
```

一句话：

```text
把小车从“能跑的协作式裸机”升级成“可维护、可观测、可扩展的协作式调度框架”。
```

#include "app.h"

#include "adc.h"
#include "app_config.h"
#include "board.h"
#include "delay.h"
#include "encoder_feedback.h"
#include "gy95.h"
#include "mission_manager.h"
#include "navigator.h"
#include "pose_estimator.h"
#include "safety_manager.h"
#include "sensor_data.h"
#include "stepper.h"
#include "telemetry.h"
#include "usart2.h"
#include "uwb_can.h"
#include "wireless.h"

/*
 * ============================================================================
 * 文件名：app.c
 * ============================================================================
 * 【文件功能】应用层启动流程实现
 * 【在系统中的角色】
 *   在完成“伪 RTOS / 协作式调度框架”改造之后，运行期业务逻辑已经不再写在这里，
 *   而是由 app_scheduler.c + app_phases.c 在主循环中按阶段调度执行。
 *
 *   因此本文件现在只承担一个非常明确的职责：
 *   按正确顺序完成系统启动初始化，确保后续调度框架接管系统时，各模块都已经
 *   处于可工作状态。
 *
 * 【为什么要单独保留这个文件】
 *   1. main.c 可以保持极简，只呈现“启动 -> 调度”的总流程。
 *   2. 初始化顺序有依赖关系，集中放在一处更容易审查和维护。
 *   3. 后续如果要加入上电自检、配置恢复、启动日志，也有固定落点。
 * ============================================================================
 */

/*
 * 【函数】app_init
 * 【功能】完成整个小车控制器的启动初始化
 * 【初始化顺序说明】
 *   1. 先更新系统时钟并初始化基础延时能力，给后续外设初始化提供时间基准。
 *   2. 初始化全局参数中心，使后续模块可以读取统一配置。
 *   3. 初始化传感器、串口、CAN 等底层外设。
 *   4. 初始化 UWB、无线、位姿估计、导航、安全、步进执行等业务模块。
 *   5. 最后使能步进驱动，准备进入调度运行。
 * 【注意】
 *   这里只做“启动一次性初始化”，不进入任何阻塞循环，也不在这里做运行期任务。
 */
void app_init(void)
{
    /* 更新 CMSIS 维护的系统时钟变量，保证后续时间相关配置使用正确的主频。 */
    SystemCoreClockUpdate();

    /* 初始化毫秒/微秒延时基础能力，部分驱动初始化阶段会用到。 */
    delay_init();

    /* 整个工程统一采用 4 位抢占优先级分组，避免各模块重复配置。 */
    NVIC_PriorityGroupConfig(NVIC_PriorityGroup_4);

    /* 参数中心必须尽早初始化，后续控制模块都从这里读取默认参数。 */
    app_config_init();

    /* === 底层传感器与通信外设初始化 === */
    Adc_Init();                  /* 气体/模拟量采样 ADC */
    I2C_GY95_GPIO_Config();      /* GY95 软件 I2C GPIO */
    Gy_Init();                   /* GY95 IMU */
    usart2_init(115200);         /* 遥测/标定串口 */
    uart4_init(115200);          /* 无线导航命令串口 */
    board_init();                /* CAN、NVIC、时钟等板级资源 */

    /* === 数据链路与感知层初始化 === */
    uwb_can_init();              /* UWB CAN 缓存与状态 */
    wireless_init();             /* 无线命令接收状态机 */
    sensor_data_init();          /* 统一传感器快照缓存 */
    pose_estimator_init();       /* 位姿估计器 */
    telemetry_init();            /* 遥测与标定命令处理 */
    encoder_feedback_init();     /* 编码器反馈 */

    /* === 任务与控制层初始化 === */
    mission_manager_init();      /* 航点/任务状态机 */
    navigator_init();            /* 导航控制器 */
    safety_manager_init();       /* 安全保护管理器 */
    stepper_init();              /* 步进驱动、TMC2209、TIM2 脉冲层 */

    /* 驱动初始化完成后再使能电机，避免上电阶段误动作。 */
    stepper_enable();
}

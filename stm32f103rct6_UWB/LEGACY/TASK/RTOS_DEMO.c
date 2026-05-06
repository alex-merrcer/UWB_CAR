#include "RTOS_DEMO.h"

/* FreeRTOS相关文件 */
#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"
#include "semphr.h"
#include "event_groups.h"
#include "stdio.h"
#include "string.h"

/* 传感器相关文件 */
#include "adc.h"
#include "gy95.h"
#include "sensor_data.h"
#include "kalman_filter.h"
#include "uwb_driver.h"
#include "pid_controller.h"

/* CAN总线相关文件 */
#include "can.h"
#include "ZDT_X42_V2.h"
#include "board.h"

/* USART2相关文件 */
#include "usart2.h"

/****************   RTOS对象定义   ****************/

// 队列句柄
QueueHandle_t xUwbQueue = NULL;
QueueHandle_t xGyroQueue = NULL;
QueueHandle_t xMotorCmdQueue = NULL;

// 互斥量句柄
SemaphoreHandle_t xDataMutex = NULL;

// 事件标志组
EventGroupHandle_t xDataReadyEvent = NULL;

/****************   任务配置定义   ****************/

#define START_PRIO      1
#define START_STK_SIZE  128
TaskHandle_t StartTask_Handler = NULL;
void StartTaskCreate(void* parameter);

#define UWB_TASK_PRIO      5
#define UWB_TASK_STK_SIZE  512
TaskHandle_t UWB_Task_Handle = NULL;
void UWB_Task(void* parameter);

#define NAV_TASK_PRIO      4
#define NAV_TASK_STK_SIZE  1024
TaskHandle_t Nav_Task_Handle = NULL;
void Nav_Task(void* parameter);

#define MOTOR_TASK_PRIO      3
#define MOTOR_TASK_STK_SIZE  512
TaskHandle_t Motor_Task_Handle = NULL;
void Motor_Task(void* parameter);

#define SENSOR_TASK_PRIO      2
#define SENSOR_TASK_STK_SIZE  512
TaskHandle_t Sensor_Task_Handle = NULL;
void Sensor_Task(void* parameter);

/**********************************************************
* @funcName ：freeRTOS_demo
* @brief    ：FreeRTOS主函数
* @param    ：void
* @retval   ：void
* @details  ：初始化硬件和RTOS对象，启动调度器
************************************************************/
void freeRTOS_demo(void)
{
    // 初始化硬件模块
    sensor_data_init();
    I2C_GY95_GPIO_Config();
    Gy_Init();
    usart2_init(115200);
    uwb_init();
    board_init();
    motion_control_init();

    // 创建队列
    xUwbQueue = xQueueCreate(5, sizeof(UwbData_t));      // UWB队列，容量5
    xGyroQueue = xQueueCreate(10, sizeof(GyroData_t));  // 陀螺仪队列，容量10
    xMotorCmdQueue = xQueueCreate(3, sizeof(MotorCmd_t));// 电机命令队列，容量3

    // 创建互斥量
    xDataMutex = xSemaphoreCreateMutex();

    // 创建事件标志组
    xDataReadyEvent = xEventGroupCreate();

    // 创建初始任务
    xTaskCreate(StartTaskCreate, "StartTaskCreate", START_STK_SIZE,
                NULL, START_PRIO, &StartTask_Handler);

    // 启动调度器
    vTaskStartScheduler();
}

/**********************************************************
* @funcName ：StartTaskCreate
* @brief    ：创建其他任务的初始任务
* @param    ：void* parameter
* @retval   ：void
* @details  ：创建所有应用任务，然后删除自己
************************************************************/
static void StartTaskCreate(void* parameter)
{
    taskENTER_CRITICAL();

    // 创建UWB任务
    xTaskCreate(UWB_Task, "UWB_Task", UWB_TASK_STK_SIZE,
                NULL, UWB_TASK_PRIO, &UWB_Task_Handle);

    // 创建导航任务
    xTaskCreate(Nav_Task, "Nav_Task", NAV_TASK_STK_SIZE,
                NULL, NAV_TASK_PRIO, &Nav_Task_Handle);

    // 创建电机任务
    xTaskCreate(Motor_Task, "Motor_Task", MOTOR_TASK_STK_SIZE,
                NULL, MOTOR_TASK_PRIO, &Motor_Task_Handle);

    // 创建传感器任务
    xTaskCreate(Sensor_Task, "Sensor_Task", SENSOR_TASK_STK_SIZE,
                NULL, SENSOR_TASK_PRIO, &Sensor_Task_Handle);

    vTaskDelete(StartTask_Handler);
    taskEXIT_CRITICAL();
}

/**********************************************************
* @funcName ：UWB_Task
* @brief    ：UWB数据采集任务（生产者）
* @param    ：void* parameter
* @retval   ：void
* @details  ：采集UWB数据，发送到队列，设置事件标志
*
* 为什么用队列而不是全局变量？
* 1. 解耦：生产者和消费者不需要知道对方的存在
* 2. 线程安全：FreeRTOS队列内部已实现同步
* 3. 缓冲：可以保存历史数据，防止丢失
* 4. 阻塞：消费者可以阻塞等待数据，不占用CPU
************************************************************/
void UWB_Task(void* parameter)
{
    UwbData_t uwb_data;
    static uint32_t timestamp = 0;

    while(1)
    {
        // 获取UWB数据
        uwb_get_position(&uwb_data);
        uwb_data.timestamp = timestamp++;

        // 发送到队列（非阻塞，如果队列满了就覆盖旧数据）
        if(xQueueSend(xUwbQueue, &uwb_data, 0) != pdPASS) {
            // 队列满了，移除最旧的数据，再发送新的
            UwbData_t temp;
            xQueueReceive(xUwbQueue, &temp, 0);
            xQueueSend(xUwbQueue, &uwb_data, 0);
        }

        // 设置UWB数据就绪事件标志
        xEventGroupSetBits(xDataReadyEvent, UWB_DATA_READY_BIT);

        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

/**********************************************************
* @funcName ：Sensor_Task
* @brief    ：传感器数据采集任务（生产者）
* @param    ：void* parameter
* @retval   ：void
* @details  ：采集陀螺仪数据，发送到队列
*
* 为什么用队列？
* - 与UWB任务同理，保证数据完整性和线程安全
************************************************************/
void Sensor_Task(void* parameter)
{
    GyroData_t gyro_data;
    static uint8_t init_flag = 0;

    if(init_flag == 0) {
        GY95_start();
        init_flag = 1;
    }

    while(1)
    {
        // 采集陀螺仪数据
        gyro_data.yaw = GY95_now();

        // 发送到队列
        xQueueSend(xGyroQueue, &gyro_data, 0);

        // 设置陀螺仪数据就绪事件标志
        xEventGroupSetBits(xDataReadyEvent, GYRO_DATA_READY_BIT);

        // 采集ADC数据（这里直接更新全局变量，因为只有这个任务写）
        g_sensor_data.gas_adc_value = Get_Adc_Average(1, 10);

        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

/**********************************************************
* @funcName ：Nav_Task
* @brief    ：导航计算任务（消费者）
* @param    ：void* parameter
* @retval   ：void
* @details  ：从队列接收数据，等待事件标志，计算控制命令
*
* 为什么用事件标志组？
* 1. 同步：等待UWB和陀螺仪数据都准备好才计算
* 2. 高效：不需要轮询检查，阻塞等待直到条件满足
* 3. 灵活：可以等待多个条件的组合（AND/OR）
*
* 裸机怎么做？
* - 用标志位+延时轮询：浪费CPU，响应慢
* - 用回调：复杂，难以维护
************************************************************/
void Nav_Task(void* parameter)
{
    UwbData_t uwb_data;
    GyroData_t gyro_data;
    MotorCmd_t motor_cmd;
    float fused_x, fused_y, fused_yaw;
    static uint8_t init_flag = 0;

    if(init_flag == 0) {
        motion_control_set_target(1.0f, 1.0f);
        init_flag = 1;
    }

    while(1)
    {
        // 等待所有数据就绪（UWB + 陀螺仪）
        xEventGroupWaitBits(xDataReadyEvent,     // 事件组
                           ALL_DATA_READY_BITS,   // 等待的位
                           pdTRUE,                // 等待后清除位
                           pdTRUE,                // 等待所有位（AND）
                           portMAX_DELAY);         // 无限等待

        // 从队列接收UWB数据（阻塞等待）
        if(xQueueReceive(xUwbQueue, &uwb_data, pdMS_TO_TICKS(100)) == pdPASS)
        {
            // 从队列接收陀螺仪数据
            if(xQueueReceive(xGyroQueue, &gyro_data, pdMS_TO_TICKS(100)) == pdPASS)
            {
                // 传感器数据融合
                sensor_fusion(&fused_x, &fused_y, &fused_yaw,
                             uwb_data.x, uwb_data.y, uwb_data.valid,
                             gyro_data.yaw);

                // 更新运动控制
                motion_control_update(fused_x, fused_y, fused_yaw);

                // 准备电机命令
                motor_cmd.linear_velocity = g_motion_cmd.linear_velocity;
                motor_cmd.angular_velocity = g_motion_cmd.angular_velocity;

                // 发送到电机命令队列
                xQueueSend(xMotorCmdQueue, &motor_cmd, 0);
            }
        }

        vTaskDelay(pdMS_TO_TICKS(50));
    }
}

/**********************************************************
* @funcName ：Motor_Task
* @brief    ：电机控制任务（消费者）
* @param    ：void* parameter
* @retval   ：void
* @details  ：从队列接收电机命令，驱动电机
*
* 为什么用队列？
* - 导航任务和电机任务解耦
* - 导航任务可以快速返回，不需要等CAN通信完成
* - 电机任务可以有自己的执行周期
************************************************************/
void Motor_Task(void* parameter)
{
    MotorCmd_t motor_cmd;
    static uint8_t init_flag = 0;

    if(init_flag == 0) {
        ZDT_X42_V2_En_Control(0x01, true, 0);
        ZDT_X42_V2_En_Control(0x02, true, 0);
        ZDT_X42_V2_Reset_CurPos_To_Zero(0x01);
        ZDT_X42_V2_Reset_CurPos_To_Zero(0x02);
        init_flag = 1;
    }

    while(1)
    {
        // 从队列接收电机命令（等待100ms超时）
        if(xQueueReceive(xMotorCmdQueue, &motor_cmd, pdMS_TO_TICKS(100)) == pdPASS)
        {
            // 差速控制计算
            float left_speed = motor_cmd.linear_velocity - motor_cmd.angular_velocity * 0.1f;
            float right_speed = motor_cmd.linear_velocity + motor_cmd.angular_velocity * 0.1f;

            // 限制速度范围
            if(left_speed > 100.0f) left_speed = 100.0f;
            if(left_speed < -100.0f) left_speed = -100.0f;
            if(right_speed > 100.0f) right_speed = 100.0f;
            if(right_speed < -100.0f) right_speed = -100.0f;

            // 发送CAN命令
            uint8_t left_dir = (left_speed >= 0) ? 0 : 1;
            uint8_t right_dir = (right_speed >= 0) ? 0 : 1;
            ZDT_X42_V2_Velocity_Control(0x01, left_dir, 1000, fabs(left_speed), 0);
            ZDT_X42_V2_Velocity_Control(0x02, right_dir, 1000, fabs(right_speed), 0);
        }
        else
        {
            // 超时没有收到命令，停止电机
            ZDT_X42_V2_Velocity_Control(0x01, 0, 1000, 0, 0);
            ZDT_X42_V2_Velocity_Control(0x02, 0, 1000, 0, 0);
        }

        vTaskDelay(pdMS_TO_TICKS(20));
    }
}

#ifndef __RTOS_DEMO_H
#define __RTOS_DEMO_H

#include "sys.h"
#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"
#include "semphr.h"
#include "event_groups.h"
#include "uwb_driver.h"

/****************   数据结构定义   ****************/

// 陀螺仪数据结构体
typedef struct {
    float yaw;         // 偏航角 (度)
    float pitch;       // 俯仰角 (度)
    float roll;        // 横滚角 (度)
} GyroData_t;

// 电机控制命令结构体
typedef struct {
    float linear_velocity;  // 线速度 (m/s)
    float angular_velocity; // 角速度 (归一化[-1,1])
} MotorCmd_t;

/****************   RTOS对象声明   ****************/

// 队列句柄
extern QueueHandle_t xUwbQueue;       // UWB数据队列
extern QueueHandle_t xGyroQueue;      // 陀螺仪数据队列
extern QueueHandle_t xMotorCmdQueue;   // 电机命令队列

// 互斥量句柄
extern SemaphoreHandle_t xDataMutex;    // 数据保护互斥量

// 事件标志组
extern EventGroupHandle_t xDataReadyEvent;  // 数据就绪事件

/****************   事件标志位定义   ****************/

#define UWB_DATA_READY_BIT    (1 << 0)  // UWB数据就绪
#define GYRO_DATA_READY_BIT   (1 << 1)  // 陀螺仪数据就绪
#define ALL_DATA_READY_BITS   (UWB_DATA_READY_BIT | GYRO_DATA_READY_BIT)

/****************   函数声明   ****************/

void freeRTOS_demo(void);

#endif

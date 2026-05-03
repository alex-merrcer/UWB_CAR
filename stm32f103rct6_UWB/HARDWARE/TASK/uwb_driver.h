#ifndef __UWB_DRIVER_H
#define __UWB_DRIVER_H

#include "sys.h"

// UWB模块状态
typedef enum {
    UWB_STATE_IDLE = 0,
    UWB_STATE_INITIALIZING,
    UWB_STATE_READY,
    UWB_STATE_ERROR
} UwbState_t;

// UWB定位数据结构体
typedef struct {
    float x;              // X坐标 (米)
    float y;              // Y坐标 (米)
    float z;              // Z坐标 (米)
    float accuracy;       // 定位精度 (米)
    uint8_t valid;        // 数据有效性标志
    uint32_t timestamp;   // 时间戳
    UwbState_t state;      // UWB模块状态
} UwbData_t;

// UWB命令定义
#define UWB_CMD_RESET        0x01
#define UWB_CMD_GET_POSITION 0x02
#define UWB_CMD_SET_MODE     0x03
#define UWB_CMD_SET_RATE     0x04

// 函数声明
void uwb_init(void);
void uwb_deinit(void);
UwbState_t uwb_get_state(void);
void uwb_get_position(UwbData_t *data);
void uwb_reset(void);
void uwb_set_update_rate(uint8_t rate);

#endif

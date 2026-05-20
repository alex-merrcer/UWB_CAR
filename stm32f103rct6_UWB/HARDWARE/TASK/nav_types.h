/*
 * ============================================================================
 * 文件名：nav_types.h
 * ============================================================================
 * 【文件功能】导航控制链共享类型定义
 * 【在系统中的角色】
 *   集中定义多个模块共享的结构体与枚举，避免同一概念在不同模块中重复定义。
 *   被 uwb_can.c、pose_estimator.c、navigator.c、mission_manager.c、
 *   safety_manager.c、telemetry.c、wireless.c 等几乎所有模块包含。
 * 【包含的类型】
 *   UwbPose         — UWB 定位结果（基站距离 + 坐标 + 状态标志）
 *   PoseEstimate    — 位姿估计器输出（位置 + 航向 + 速度）
 *   Waypoint        — 单航点坐标
 *   MissionRoute    — 航线任务缓存（多航点）
 *   NavCommandType  — 导航命令类型枚举
 *   NavCommand      — 导航命令统一封装
 *   NavState        — 导航状态机枚举
 *   MotorSetpoint   — 电机控制层统一命令
 *   SafetyStatus    — 安全保护状态位集合
 *   SafetyFlagMask  — 安全标志位掩码枚举
 * ============================================================================
 */
#ifndef __NAV_TYPES_H
#define __NAV_TYPES_H

#include "sys.h"

/* ---- 系统常量 ---- */
#define UWB_ANCHOR_COUNT      4U   /* UWB 基站数量（4 个锚点） */
#define MISSION_MAX_WAYPOINTS 8U   /* 航线最大航点数量 */

/*
 * 【结构体】UwbPose — UWB 侧缓存的一帧定位结果
 * 【数据来源】F4 侧通过 CAN 总线下发，uwb_can.c 解析后存储
 * 【字段说明】
 *   dist_mm[4]   — 4 个基站的测距结果（毫米），-1 表示无效
 *   x_m, y_m     — 三边测量解算的坐标（米）
 *   valid_mask   — 有效基站掩码（bit0~3 对应基站 0~3，1=有效）
 *   solve_ok     — 解算成功标志（1=坐标有效）
 *   seq          — 帧序号（用于检测数据更新）
 *   tag_addr     — 标签地址
 *   rx_time_ms   — 接收时间戳（毫秒）
 *   fresh        — 新数据标志（1=有未消费的新数据）
 *   stale        — 数据过期标志（1=长时间未更新）
 *   fault        — 通信故障标志（1=CAN 通信异常）
 */
typedef struct
{
    int32_t dist_mm[UWB_ANCHOR_COUNT];   /* 4 个基站距离（mm） */
    float x_m;                           /* 解算坐标 X（m） */
    float y_m;                           /* 解算坐标 Y（m） */
    uint8_t valid_mask;                  /* 有效基站掩码 */
    uint8_t solve_ok;                    /* 解算成功标志 */
    uint8_t seq;                         /* 帧序号 */
    uint8_t tag_addr;                    /* 标签地址 */
    uint32_t rx_time_ms;                 /* 接收时间戳 */
    uint8_t fresh;                       /* 新数据标志 */
    uint8_t stale;                       /* 数据过期标志 */
    uint8_t fault;                       /* 通信故障标志 */
} UwbPose;

/*
 * 【结构体】PoseEstimate — 位姿估计器输出结果
 * 【数据来源】pose_estimator.c 融合 UWB + IMU + 编码器后输出
 * 【字段说明】
 *   x_m, y_m       — 融合后的位置坐标（米）
 *   yaw_deg        — 融合后的航向角（度，0°=X轴正方向，逆时针正）
 *   raw_yaw_deg    — IMU 原始航向角（未融合，度）
 *   speed_mps      — 当前线速度（米/秒）
 *   yaw_rate_dps   — 航向角速度（度/秒）
 *   position_valid — 位置有效标志（1=UWB 定位可用）
 *   yaw_valid      — 航向有效标志（1=IMU 数据可用）
 *   fresh          — 数据更新标志（1=有新数据待消费）
 *   update_time_ms — 最后更新时间戳
 */
typedef struct
{
    float x_m;               /* 位置 X（m） */
    float y_m;               /* 位置 Y（m） */
    float yaw_deg;           /* 融合航向角（°） */
    float raw_yaw_deg;       /* IMU 原始航向角（°） */
    float speed_mps;         /* 线速度（m/s） */
    float yaw_rate_dps;      /* 航向角速度（°/s） */
    uint8_t position_valid;  /* 位置有效标志 */
    uint8_t yaw_valid;       /* 航向有效标志 */
    uint8_t fresh;           /* 数据更新标志 */
    uint32_t update_time_ms; /* 最后更新时间 */
} PoseEstimate;

/*
 * 【结构体】Waypoint — 单个航点坐标
 * 【说明】坐标系为 UWB 全局坐标系，单位为米
 */
typedef struct
{
    float x_m;   /* 航点 X 坐标（m） */
    float y_m;   /* 航点 Y 坐标（m） */
} Waypoint;

/*
 * 【结构体】MissionRoute — 航线任务缓存
 * 【字段说明】
 *   points[8]    — 航点数组（最多 8 个航点）
 *   count        — 航点总数
 *   index        — 当前目标航点索引
 *   active       — 航线激活标志（1=正在执行）
 *   updated_at_ms — 航线更新时间戳
 */
typedef struct
{
    Waypoint points[MISSION_MAX_WAYPOINTS];   /* 航点数组 */
    uint8_t count;        /* 航点总数 */
    uint8_t index;        /* 当前目标航点索引 */
    uint8_t active;       /* 航线激活标志 */
    uint32_t updated_at_ms;   /* 航线更新时间 */
} MissionRoute;

/*
 * 【枚举】NavCommandType — 导航命令类型
 * 【值说明】
 *   NAV_CMD_NONE           = 0x00 — 无命令
 *   NAV_CMD_SET_TARGET     = 0x01 — 设置单点导航目标
 *   NAV_CMD_EMERGENCY_STOP = 0x02 — 急停
 *   NAV_CMD_RETURN_ORIGIN  = 0x03 — 返回原点
 *   NAV_CMD_SET_ROUTE      = 0x04 — 下发多点航线
 */
typedef enum
{
    NAV_CMD_NONE = 0x00,
    NAV_CMD_SET_TARGET = 0x01,
    NAV_CMD_EMERGENCY_STOP = 0x02,
    NAV_CMD_RETURN_ORIGIN = 0x03,
    NAV_CMD_SET_ROUTE = 0x04
} NavCommandType;

/*
 * 【结构体】NavCommand — 导航命令统一封装
 * 【说明】wireless.c 和 telemetry.c 生成命令，mission_manager.c 消费
 * 【字段说明】
 *   type       — 命令类型
 *   route      — 航线数据（单点命令也复用此结构，count=1）
 *   valid      — 命令有效标志（1=有待消费的命令）
 *   rx_time_ms — 命令接收时间
 */
typedef struct
{
    NavCommandType type;     /* 命令类型 */
    MissionRoute route;      /* 航线数据 */
    uint8_t valid;           /* 命令有效标志 */
    uint32_t rx_time_ms;     /* 接收时间 */
} NavCommand;

/*
 * 【枚举】NavState — 导航状态机
 * 【状态流转】
 *   INIT → IDLE → WAIT_UWB → ALIGN → DRIVE → WAYPOINT_ARRIVED
 *                                                      ↓
 *                                              MISSION_DONE（所有航点到达）
 *   任意状态 → FAULT（安全故障）
 * 【各状态含义】
 *   INIT               — 系统初始化中
 *   IDLE               — 空闲，等待任务
 *   WAIT_UWB           — 等待 UWB 定位数据就绪
 *   ALIGN              — 原地旋转对准目标方向
 *   DRIVE              — 向目标航点行驶
 *   WAYPOINT_ARRIVED   — 到达当前航点，准备切换下一个
 *   MISSION_DONE       — 所有航点到达，任务完成
 *   FAULT              — 安全故障，停止运动
 */
typedef enum
{
    NAV_STATE_INIT = 0,
    NAV_STATE_IDLE,
    NAV_STATE_WAIT_UWB,
    NAV_STATE_ALIGN,
    NAV_STATE_DRIVE,
    NAV_STATE_WAYPOINT_ARRIVED,
    NAV_STATE_MISSION_DONE,
    NAV_STATE_FAULT
} NavState;

/*
 * 【结构体】MotorSetpoint — 电机控制层统一命令
 * 【说明】navigator.c 生成，stepper.c 消费
 * 【字段说明】
 *   linear_mps       — 目标线速度（米/秒），正=前进
 *   angular_rps      — 目标角速度（弧度/秒），正=逆时针
 *   left_steps_per_s  — 左轮目标步频（预留，实际由差速公式计算）
 *   right_steps_per_s — 右轮目标步频（预留）
 *   enabled          — 电机使能标志
 */
typedef struct
{
    float linear_mps;        /* 目标线速度（m/s） */
    float angular_rps;       /* 目标角速度（rad/s） */
    float left_steps_per_s;  /* 左轮步频（预留） */
    float right_steps_per_s; /* 右轮步频（预留） */
    uint8_t enabled;         /* 电机使能标志 */
} MotorSetpoint;

/*
 * 【结构体】SafetyStatus — 安全保护状态位集合
 * 【说明】safety_manager.c 维护，telemetry.c 查询上报
 * 【字段说明】
 *   fault_active          — 总故障标志（任一子故障置位时为 1）
 *   estop_latched         — 急停锁定标志（收到急停命令后置 1，需手动清除）
 *   uwb_timeout           — UWB 数据超时（长时间未收到新数据）
 *   uwb_unreliable        — UWB 数据不可靠（stale 标志）
 *   insufficient_anchors  — 有效基站数不足（< 3 个）
 *   pose_invalid          — 位姿无效（解算失败）
 *   solve_invalid         — 解算无效（三边测量失败）
 *   motor_stall           — 电机堵转
 *   encoder_fault         — 编码器故障
 */
typedef struct
{
    uint8_t fault_active;         /* 总故障标志 */
    uint8_t estop_latched;        /* 急停锁定 */
    uint8_t uwb_timeout;          /* UWB 超时 */
    uint8_t uwb_unreliable;       /* UWB 不可靠 */
    uint8_t insufficient_anchors; /* 基站不足 */
    uint8_t pose_invalid;         /* 位姿无效 */
    uint8_t solve_invalid;        /* 解算无效 */
    uint8_t motor_stall;          /* 电机堵转 */
    uint8_t encoder_fault;        /* 编码器故障 */
} SafetyStatus;

/*
 * 【枚举】SafetyFlagMask — 安全标志位掩码
 * 【用途】与位操作配合使用，用于遥测上报中的位域编码
 * 【说明】每个标志占 1 bit，可组合为 uint16_t 上报
 */
typedef enum
{
    SAFETY_FLAG_FAULT_ACTIVE        = (1U << 0),   /* bit0: 总故障 */
    SAFETY_FLAG_ESTOP_LATCHED       = (1U << 1),   /* bit1: 急停锁定 */
    SAFETY_FLAG_UWB_TIMEOUT         = (1U << 2),   /* bit2: UWB 超时 */
    SAFETY_FLAG_UWB_UNRELIABLE      = (1U << 3),   /* bit3: UWB 不可靠 */
    SAFETY_FLAG_INSUFFICIENT_ANCHOR = (1U << 4),   /* bit4: 基站不足 */
    SAFETY_FLAG_POSE_INVALID        = (1U << 5),   /* bit5: 位姿无效 */
    SAFETY_FLAG_SOLVE_INVALID       = (1U << 6),   /* bit6: 解算无效 */
    SAFETY_FLAG_MOTOR_STALL         = (1U << 7),   /* bit7: 电机堵转 */
    SAFETY_FLAG_ENCODER_FAULT       = (1U << 8)    /* bit8: 编码器故障 */
} SafetyFlagMask;

#endif

#include "telemetry.h"

#include "app_config.h"
#include "app_scheduler.h"
#include "encoder_feedback.h"
#include "gy95.h"
#include "mission_manager.h"
#include "safety_manager.h"
#include "stepper.h"
#include "usart2.h"

/*
 * ============================================================================
 * 文件名：telemetry.c
 * ============================================================================
 * 【文件功能】遥测通信、标定命令、手动接管与调度诊断实现
 * 【在系统中的角色】
 *   该模块是控制器和上位机之间最核心的交互通道之一，当前主要承担四类职责：
 *   1. 通过 USART2 接收上位机命令帧；
 *   2. 解析标定、参数调整、手动驱动等命令；
 *   3. 定期把导航、位姿、安全、执行层状态打包回传；
 *   4. 在需要时把协作式调度器的 phase profiling 信息导出。
 *
 * 【为什么把这些功能放在一起】
 *   因为它们都属于“面向外部调试和联调”的接口层：
 *   - 标定需要命令入口；
 *   - 手动驱动需要临时接管控制权；
 *   - 调参和故障分析需要状态回传；
 *   - 调度框架优化需要 phase 统计数据。
 *
 * 【协议概念】
 *   接收帧： [0x55][LEN][CMD][PAYLOAD...][CHK]
 *   发送帧： [0x5A][LEN][TYPE][PAYLOAD...][CHK]
 *
 *   其中 LEN 表示“类型/命令字节 + payload”的长度，CHK 为累加和校验。
 * ============================================================================
 */

#define TELEMETRY_RX_HEADER      0x55U
#define TELEMETRY_TX_HEADER      0x5AU
#define TELEMETRY_FRAME_MAX_LEN  64U

/* Host-to-controller commands. */
#define TELEMETRY_CMD_PING             0x01U
#define TELEMETRY_CMD_STATUS_ONCE      0x02U
#define TELEMETRY_CMD_CAL_MODE         0x10U
#define TELEMETRY_CMD_ZERO_IMU         0x11U
#define TELEMETRY_CMD_RESET_ENCODER    0x12U
#define TELEMETRY_CMD_MANUAL_DRIVE     0x13U
#define TELEMETRY_CMD_SET_GEOMETRY     0x14U
#define TELEMETRY_CMD_SET_ENCODER_INV  0x15U
#define TELEMETRY_CMD_SET_WHEEL_PI     0x16U
#define TELEMETRY_CMD_PROF_QUERY       0x17U

/* Controller-to-host responses. */
#define TELEMETRY_RSP_ACK    0x81U
#define TELEMETRY_RSP_STATE  0x82U
#define TELEMETRY_RSP_MOTION 0x83U
#define TELEMETRY_RSP_PROF   0x84U

/*
 * 【结构体】TelemetryRuntime_t
 * 【功能】保存遥测模块自身的运行时状态
 * 【字段说明】
 *   calibration_mode   当前是否处于标定模式
 *   manual_linear_mps  手动接管时的线速度命令
 *   manual_angular_rps 手动接管时的角速度命令
 *   manual_expire_ms   手动命令的超时时刻，超时后自动失效
 *   state_frame_pending 是否强制发送一次状态帧
 */
typedef struct
{
    uint8_t calibration_mode;
    float manual_linear_mps;
    float manual_angular_rps;
    uint32_t manual_expire_ms;
    uint8_t state_frame_pending;
} TelemetryRuntime_t;

static volatile uint8_t g_frame_ready = 0U;                /* 是否有完整帧待主循环处理 */
static volatile uint8_t g_frame_length = 0U;               /* 待处理完整帧长度 */
static uint8_t g_frame_buffer[TELEMETRY_FRAME_MAX_LEN];    /* 主循环消费的帧副本 */
static uint8_t g_rx_buffer[TELEMETRY_FRAME_MAX_LEN];       /* 中断侧组帧缓冲区 */
static uint8_t g_rx_index = 0U;                            /* 当前已接收字节数 */
static uint8_t g_expected_total = 0U;                      /* 当前帧预期总长度 */
static TelemetryRuntime_t g_runtime;                       /* 遥测模块运行态 */
static uint32_t g_last_periodic_ms = 0U;                   /* 上一次周期遥测发送时刻 */

/*
 * 【函数】telemetry_checksum
 * 【功能】计算简单累加和校验
 * 【说明】对帧头到最后一个有效数据字节做 8 位累加，用于轻量校验。
 */
static uint8_t telemetry_checksum(const uint8_t *data, uint8_t len)
{
    uint8_t checksum = 0U;
    uint8_t index;

    for (index = 0U; index < len; ++index)
    {
        checksum = (uint8_t)(checksum + data[index]);
    }

    return checksum;
}

/*
 * 【函数】telemetry_send_frame
 * 【功能】组装并发送一帧上位机协议数据
 * 【参数】
 *   type        发送帧类型，例如 ACK/STATE/MOTION/PROF
 *   payload     负载指针
 *   payload_len 负载长度
 * 【说明】
 *   该函数统一负责填充帧头、长度、校验和，其他发送函数只需要准备 payload。
 */
static void telemetry_send_frame(uint8_t type, const uint8_t *payload, uint8_t payload_len)
{
    uint8_t frame[TELEMETRY_FRAME_MAX_LEN];
    uint8_t total_len;
    uint8_t index;

    if (payload_len > (uint8_t)(TELEMETRY_FRAME_MAX_LEN - 4U))
    {
        return;
    }

    frame[0] = TELEMETRY_TX_HEADER;
    frame[1] = (uint8_t)(payload_len + 1U);
    frame[2] = type;

    for (index = 0U; index < payload_len; ++index)
    {
        frame[3U + index] = payload[index];
    }

    total_len = (uint8_t)(payload_len + 3U);
    frame[total_len] = telemetry_checksum(frame, total_len);
    usart2_write_bytes(frame, (uint16_t)(total_len + 1U));
}

/*
 * 【函数】telemetry_send_ack
 * 【功能】发送命令应答帧
 * 【参数】
 *   command 当前响应的是哪个命令
 *   result  处理结果，1 表示成功，0 表示失败或参数非法
 */
static void telemetry_send_ack(uint8_t command, uint8_t result)
{
    uint8_t payload[2];

    payload[0] = command;
    payload[1] = result;
    telemetry_send_frame(TELEMETRY_RSP_ACK, payload, 2U);
}

/*
 * 【函数】telemetry_reset_rx
 * 【功能】复位接收状态机
 * 【用途】在发现长度非法、缓冲区溢出或一帧处理结束后调用。
 */
static void telemetry_reset_rx(void)
{
    g_rx_index = 0U;
    g_expected_total = 0U;
}

/*
 * 【函数】telemetry_float_to_i16
 * 【功能】把浮点数按缩放倍数转换成 int16，超范围时自动饱和
 * 【用途】遥测上报时经常需要把浮点物理量压缩成短整型，提高传输效率。
 */
static int16_t telemetry_float_to_i16(float value, float scale)
{
    float scaled = value * scale;

    if (scaled > 32767.0f)
    {
        return 32767;
    }
    if (scaled < -32768.0f)
    {
        return -32768;
    }
    return (int16_t)scaled;
}

/*
 * 【函数】telemetry_send_state
 * 【功能】发送状态摘要帧
 * 【内容】
 *   该帧主要用于告诉上位机“系统现在处于什么状态”，包括：
 *   - 当前时刻
 *   - 导航状态机状态
 *   - 是否在标定模式
 *   - 路线是否激活
 *   - UWB 有效掩码与 solve_ok
 *   - 安全状态位掩码
 *   - pose 是否有效
 */
static void telemetry_send_state(uint32_t now_ms, const TelemetrySnapshot_t *snapshot)
{
    uint8_t payload[14];
    uint16_t safety_mask = safety_manager_get_mask(snapshot->safety_status);

    payload[0] = (uint8_t)(now_ms & 0xFFU);
    payload[1] = (uint8_t)((now_ms >> 8) & 0xFFU);
    payload[2] = (uint8_t)((now_ms >> 16) & 0xFFU);
    payload[3] = (uint8_t)((now_ms >> 24) & 0xFFU);
    payload[4] = (uint8_t)snapshot->nav_state;
    payload[5] = g_runtime.calibration_mode;
    payload[6] = snapshot->route ? snapshot->route->active : 0U;
    payload[7] = snapshot->route ? snapshot->route->index : 0U;
    payload[8] = snapshot->route ? snapshot->route->count : 0U;
    payload[9] = snapshot->uwb_pose ? snapshot->uwb_pose->valid_mask : 0U;
    payload[10] = snapshot->uwb_pose ? snapshot->uwb_pose->solve_ok : 0U;
    payload[11] = (uint8_t)(safety_mask & 0xFFU);
    payload[12] = (uint8_t)((safety_mask >> 8) & 0xFFU);
    payload[13] = (uint8_t)((snapshot->pose && snapshot->pose->position_valid) ? 1U : 0U) |
                  (uint8_t)((snapshot->pose && snapshot->pose->yaw_valid) ? 0x02U : 0x00U);

    telemetry_send_frame(TELEMETRY_RSP_STATE, payload, 14U);
}

/*
 * 【函数】telemetry_send_motion
 * 【功能】发送运动学细节帧
 * 【内容】
 *   该帧更偏向调试导航效果，主要包括：
 *   - 当前位姿
 *   - 当前目标点
 *   - 距离误差、航向误差
 *   - 左右轮反馈速度
 *   - 左右轮驱动步频
 *   - 是否处于纯转向模式
 */
static void telemetry_send_motion(const TelemetrySnapshot_t *snapshot)
{
    uint8_t payload[26];
    int16_t x_cm = 0;
    int16_t y_cm = 0;
    int16_t yaw_cdeg = 0;
    int16_t target_x_cm = 0;
    int16_t target_y_cm = 0;
    int16_t dist_cm = 0;
    int16_t heading_cdeg = 0;
    int16_t left_mmps = 0;
    int16_t right_mmps = 0;
    int16_t left_drive_sps = 0;
    int16_t right_drive_sps = 0;
    StepperStatus_t stepper_status;
    const StepperStatus_t *stepper = stepper_get_status();

    if (snapshot->pose)
    {
        x_cm = telemetry_float_to_i16(snapshot->pose->x_m, 100.0f);
        y_cm = telemetry_float_to_i16(snapshot->pose->y_m, 100.0f);
        yaw_cdeg = telemetry_float_to_i16(snapshot->pose->yaw_deg, 100.0f);
    }

    if (snapshot->target_valid)
    {
        target_x_cm = telemetry_float_to_i16(snapshot->active_target.x_m, 100.0f);
        target_y_cm = telemetry_float_to_i16(snapshot->active_target.y_m, 100.0f);
    }

    if (snapshot->navigator_status)
    {
        dist_cm = telemetry_float_to_i16(snapshot->navigator_status->distance_error_m, 100.0f);
        heading_cdeg = telemetry_float_to_i16(snapshot->navigator_status->heading_error_deg, 100.0f);
    }

    if (snapshot->encoder_feedback)
    {
        left_mmps = telemetry_float_to_i16(snapshot->encoder_feedback->left_speed_mps, 1000.0f);
        right_mmps = telemetry_float_to_i16(snapshot->encoder_feedback->right_speed_mps, 1000.0f);
    }

    stepper_status = *stepper;
    left_drive_sps = telemetry_float_to_i16(stepper_status.left_drive_steps_per_s, 1.0f);
    right_drive_sps = telemetry_float_to_i16(stepper_status.right_drive_steps_per_s, 1.0f);

    payload[0] = (uint8_t)(x_cm >> 8);
    payload[1] = (uint8_t)x_cm;
    payload[2] = (uint8_t)(y_cm >> 8);
    payload[3] = (uint8_t)y_cm;
    payload[4] = (uint8_t)(yaw_cdeg >> 8);
    payload[5] = (uint8_t)yaw_cdeg;
    payload[6] = (uint8_t)(target_x_cm >> 8);
    payload[7] = (uint8_t)target_x_cm;
    payload[8] = (uint8_t)(target_y_cm >> 8);
    payload[9] = (uint8_t)target_y_cm;
    payload[10] = (uint8_t)(dist_cm >> 8);
    payload[11] = (uint8_t)dist_cm;
    payload[12] = (uint8_t)(heading_cdeg >> 8);
    payload[13] = (uint8_t)heading_cdeg;
    payload[14] = (uint8_t)(left_mmps >> 8);
    payload[15] = (uint8_t)left_mmps;
    payload[16] = (uint8_t)(right_mmps >> 8);
    payload[17] = (uint8_t)right_mmps;
    payload[18] = (uint8_t)(left_drive_sps >> 8);
    payload[19] = (uint8_t)left_drive_sps;
    payload[20] = (uint8_t)(right_drive_sps >> 8);
    payload[21] = (uint8_t)right_drive_sps;
    payload[22] = (uint8_t)stepper_status.enabled;
    payload[23] = (uint8_t)(snapshot->navigator_status ? snapshot->navigator_status->rotating_only : 0U);
    payload[24] = (uint8_t)(stepper_status.left_command_steps_per_s >= 0.0f ? 0U : 1U);
    payload[25] = (uint8_t)(stepper_status.right_command_steps_per_s >= 0.0f ? 0U : 1U);

    telemetry_send_frame(TELEMETRY_RSP_MOTION, payload, 26U);
}

/*
 * 【函数】telemetry_send_prof_phase
 * 【功能】发送单个 phase 的 profiling 结果
 * 【用途】
 *   配合协作式调度框架，可让上位机看到每个 phase 的：
 *   - 名称
 *   - 周期
 *   - 最近耗时
 *   - 最大耗时
 *   - 运行次数
 *   - 跳过次数
 *   - 超预算次数
 */
static void telemetry_send_prof_phase(
    uint8_t phase_index,
    const AppPhaseSnapshot_t *phase)
{
    uint8_t payload[36];
    uint8_t name_index;

    if (phase == 0)
    {
        return;
    }

    payload[0] = phase_index;

    for (name_index = 0U; name_index < 12U; ++name_index)
    {
        payload[1U + name_index] = 0U;
        if ((phase->name != 0) && (phase->name[name_index] != '\0'))
        {
            payload[1U + name_index] = (uint8_t)phase->name[name_index];
        }
    }

    payload[13] = phase->enabled;
    payload[14] = (uint8_t)(phase->period_ms & 0xFFU);
    payload[15] = (uint8_t)((phase->period_ms >> 8) & 0xFFU);
    payload[16] = (uint8_t)((phase->period_ms >> 16) & 0xFFU);
    payload[17] = (uint8_t)((phase->period_ms >> 24) & 0xFFU);
    payload[18] = (uint8_t)(phase->last_cost_us & 0xFFU);
    payload[19] = (uint8_t)((phase->last_cost_us >> 8) & 0xFFU);
    payload[20] = (uint8_t)((phase->last_cost_us >> 16) & 0xFFU);
    payload[21] = (uint8_t)((phase->last_cost_us >> 24) & 0xFFU);
    payload[22] = (uint8_t)(phase->max_cost_us & 0xFFU);
    payload[23] = (uint8_t)((phase->max_cost_us >> 8) & 0xFFU);
    payload[24] = (uint8_t)((phase->max_cost_us >> 16) & 0xFFU);
    payload[25] = (uint8_t)((phase->max_cost_us >> 24) & 0xFFU);
    payload[26] = (uint8_t)(phase->run_count & 0xFFU);
    payload[27] = (uint8_t)((phase->run_count >> 8) & 0xFFU);
    payload[28] = (uint8_t)((phase->run_count >> 16) & 0xFFU);
    payload[29] = (uint8_t)((phase->run_count >> 24) & 0xFFU);
    payload[30] = (uint8_t)(phase->skip_count & 0xFFU);
    payload[31] = (uint8_t)((phase->skip_count >> 8) & 0xFFU);
    payload[32] = (uint8_t)(phase->overrun_count & 0xFFU);
    payload[33] = (uint8_t)((phase->overrun_count >> 8) & 0xFFU);
    payload[34] = (uint8_t)((phase->overrun_count >> 16) & 0xFFU);
    payload[35] = (uint8_t)((phase->overrun_count >> 24) & 0xFFU);

    telemetry_send_frame(TELEMETRY_RSP_PROF, payload, 36U);
}

/*
 * 【函数】telemetry_send_prof_dump
 * 【功能】把整个调度表的 profiling 信息逐 phase 发送出去
 */
static void telemetry_send_prof_dump(void)
{
    uint32_t phase_count = app_scheduler_get_phase_count();
    uint32_t phase_index;
    AppPhaseSnapshot_t snapshot;

    for (phase_index = 0U; phase_index < phase_count; ++phase_index)
    {
        if (app_scheduler_get_phase_snapshot(
                (AppPhaseId_t)phase_index,
                &snapshot))
        {
            telemetry_send_prof_phase((uint8_t)phase_index, &snapshot);
        }
    }
}

/*
 * 【函数】telemetry_init
 * 【功能】初始化遥测模块
 * 【说明】
 *   这里只清理软件状态机和运行时变量，不负责 USART2 的底层初始化。
 */
void telemetry_init(void)
{
    g_frame_ready = 0U;
    g_frame_length = 0U;
    telemetry_reset_rx();
    g_runtime.calibration_mode = 0U;
    g_runtime.manual_linear_mps = 0.0f;
    g_runtime.manual_angular_rps = 0.0f;
    g_runtime.manual_expire_ms = 0U;
    g_runtime.state_frame_pending = 1U;
    g_last_periodic_ms = 0U;
}

/*
 * 【函数】telemetry_rx_byte
 * 【功能】逐字节接收上位机命令帧
 * 【调用场景】USART2 接收中断
 * 【状态机逻辑】
 *   1. 等待帧头 0x55；
 *   2. 接收长度字节并计算总帧长；
 *   3. 继续接收剩余字节；
 *   4. 长度满足后校验 checksum；
 *   5. 校验通过则把整帧复制到主循环可安全消费的缓冲区。
 */
void telemetry_rx_byte(uint8_t data)
{
    if (g_rx_index == 0U)
    {
        if (data == TELEMETRY_RX_HEADER)
        {
            g_rx_buffer[g_rx_index++] = data;
        }
        return;
    }

    if (g_rx_index == 1U)
    {
        if ((data == 0U) || ((uint8_t)(data + 3U) > TELEMETRY_FRAME_MAX_LEN))
        {
            telemetry_reset_rx();
            return;
        }

        g_rx_buffer[g_rx_index++] = data;
        g_expected_total = (uint8_t)(data + 3U);
        return;
    }

    if (g_rx_index < TELEMETRY_FRAME_MAX_LEN)
    {
        g_rx_buffer[g_rx_index++] = data;
    }
    else
    {
        telemetry_reset_rx();
        return;
    }

    if ((g_expected_total != 0U) && (g_rx_index >= g_expected_total))
    {
        if (!g_frame_ready &&
            (telemetry_checksum(g_rx_buffer, (uint8_t)(g_expected_total - 1U)) ==
             g_rx_buffer[g_expected_total - 1U]))
        {
            uint8_t index;

            for (index = 0U; index < g_expected_total; ++index)
            {
                g_frame_buffer[index] = g_rx_buffer[index];
            }
            g_frame_length = g_expected_total;
            g_frame_ready = 1U;
        }

        telemetry_reset_rx();
    }
}

/*
 * 【函数】telemetry_handle_frame
 * 【功能】在主循环上下文中处理一帧已经接收完成的命令
 * 【为什么要分成两步】
 *   - 接收中断里只做轻量组帧，不做复杂业务处理；
 *   - 真正的命令解释、参数更新、状态切换放在主循环里做，更安全也更可控。
 */
static void telemetry_handle_frame(uint32_t now_ms)
{
    uint8_t local_frame[TELEMETRY_FRAME_MAX_LEN];
    uint8_t frame_length;
    uint8_t command;
    uint8_t payload_len;
    uint8_t result = 0U;
    uint8_t index;

    /* 先在临界区内把中断侧准备好的完整帧复制到本地缓冲区。 */
    INTX_DISABLE();
    frame_length = g_frame_length;
    for (index = 0U; index < frame_length; ++index)
    {
        local_frame[index] = g_frame_buffer[index];
    }
    g_frame_ready = 0U;
    g_frame_length = 0U;
    INTX_ENABLE();

    if (frame_length < 4U)
    {
        return;
    }

    command = local_frame[2];
    payload_len = (uint8_t)(local_frame[1] - 1U);

    switch (command)
    {
        case TELEMETRY_CMD_PING:
            /* 心跳测试：只要协议正确到达，就返回成功。 */
            result = 1U;
            break;

        case TELEMETRY_CMD_STATUS_ONCE:
            /* 请求立即额外发送一组状态帧，不必等周期上报。 */
            g_runtime.state_frame_pending = 1U;
            result = 1U;
            break;

        case TELEMETRY_CMD_CAL_MODE:
            if (payload_len >= 1U)
            {
                g_runtime.calibration_mode = local_frame[3] ? 1U : 0U;
                if (!g_runtime.calibration_mode)
                {
                    /* 退出标定模式时，顺带清理手动速度，避免残留接管命令继续生效。 */
                    g_runtime.manual_linear_mps = 0.0f;
                    g_runtime.manual_angular_rps = 0.0f;
                    g_runtime.manual_expire_ms = 0U;
                }
                result = 1U;
            }
            break;

        case TELEMETRY_CMD_ZERO_IMU:
            /* 将当前航向定义为新零点，便于实车标定。 */
            gy95_zero_reference();
            result = 1U;
            break;

        case TELEMETRY_CMD_RESET_ENCODER:
            /* 清零编码器计数，常用于里程校准或调试。 */
            encoder_feedback_reset_counts();
            result = 1U;
            break;

        case TELEMETRY_CMD_MANUAL_DRIVE:
            if (payload_len >= 6U)
            {
                int16_t linear_mmps =
                    (int16_t)(((uint16_t)local_frame[3] << 8) | local_frame[4]);
                int16_t angular_millirad =
                    (int16_t)(((uint16_t)local_frame[5] << 8) | local_frame[6]);
                uint16_t hold_ms =
                    (uint16_t)(((uint16_t)local_frame[7] << 8) | local_frame[8]);

                g_runtime.manual_linear_mps = ((float)linear_mmps) / 1000.0f;
                g_runtime.manual_angular_rps =
                    ((float)angular_millirad) / 1000.0f;
                g_runtime.manual_expire_ms =
                    now_ms +
                    ((hold_ms != 0U) ? hold_ms
                                     : app_config_get()->manual_drive_timeout_ms);
                result = 1U;
            }
            break;

        case TELEMETRY_CMD_SET_GEOMETRY:
            /* 在线修改轮半径、轮距、编码器 CPR，便于无实物调参和后续实车标定。 */
            if (payload_len >= 6U)
            {
                uint16_t wheel_radius_mm =
                    (uint16_t)(((uint16_t)local_frame[3] << 8) | local_frame[4]);
                uint16_t track_width_mm =
                    (uint16_t)(((uint16_t)local_frame[5] << 8) | local_frame[6]);
                uint16_t encoder_cpr =
                    (uint16_t)(((uint16_t)local_frame[7] << 8) | local_frame[8]);

                app_config_set_geometry(
                    wheel_radius_mm,
                    track_width_mm,
                    encoder_cpr);
                result = 1U;
            }
            break;

        case TELEMETRY_CMD_SET_ENCODER_INV:
            /* 在线设置左右编码器方向反转。 */
            if (payload_len >= 2U)
            {
                app_config_set_encoder_reverse(
                    (int8_t)local_frame[3],
                    (int8_t)local_frame[4]);
                result = 1U;
            }
            break;

        case TELEMETRY_CMD_SET_WHEEL_PI:
            /* 在线设置轮速 PI 参数，用于闭环调试。 */
            if (payload_len >= 4U)
            {
                uint16_t kp_milli =
                    (uint16_t)(((uint16_t)local_frame[3] << 8) | local_frame[4]);
                uint16_t ki_milli =
                    (uint16_t)(((uint16_t)local_frame[5] << 8) | local_frame[6]);

                app_config_set_wheel_speed_pi(kp_milli, ki_milli);
                result = 1U;
            }
            break;

        case TELEMETRY_CMD_PROF_QUERY:
            /* 请求导出调度器 profiling 结果。 */
            result = 1U;
            break;

        default:
            break;
    }

    telemetry_send_ack(command, result);

    if ((command == TELEMETRY_CMD_PROF_QUERY) && (result == 1U))
    {
        telemetry_send_prof_dump();
    }
}

/*
 * 【函数】telemetry_process
 * 【功能】主循环中的遥测周期处理
 * 【内容】
 *   1. 若有待处理命令帧，则先处理命令；
 *   2. 若手动接管超时，则自动清除手动命令；
 *   3. 若到达周期上报时间，或者被请求立即上报，则发送状态帧和运动帧。
 */
void telemetry_process(uint32_t now_ms, const TelemetrySnapshot_t *snapshot)
{
    const AppConfig_t *config = app_config_get();

    if (g_frame_ready)
    {
        telemetry_handle_frame(now_ms);
    }

    if ((g_runtime.manual_expire_ms != 0U) &&
        (now_ms >= g_runtime.manual_expire_ms))
    {
        g_runtime.manual_linear_mps = 0.0f;
        g_runtime.manual_angular_rps = 0.0f;
        g_runtime.manual_expire_ms = 0U;
    }

    if ((snapshot == 0) ||
        ((g_last_periodic_ms != 0U) &&
         ((now_ms - g_last_periodic_ms) < config->telemetry_period_ms) &&
         !g_runtime.state_frame_pending))
    {
        return;
    }

    telemetry_send_state(now_ms, snapshot);
    telemetry_send_motion(snapshot);
    g_runtime.state_frame_pending = 0U;
    g_last_periodic_ms = now_ms;
}

/*
 * 【函数】telemetry_is_calibration_mode
 * 【功能】查询当前是否处于标定模式
 */
uint8_t telemetry_is_calibration_mode(void)
{
    return g_runtime.calibration_mode;
}

/*
 * 【函数】telemetry_get_manual_override
 * 【功能】查询当前是否存在有效的手动接管命令
 * 【参数】
 *   now_ms  当前系统时间
 *   command 若存在有效手动命令，则写出对应的运动设定值
 * 【返回值】
 *   1 = 当前应该采用手动命令
 *   0 = 当前不应采用手动命令
 */
uint8_t telemetry_get_manual_override(uint32_t now_ms, MotorSetpoint *command)
{
    if ((command == 0) ||
        !g_runtime.calibration_mode ||
        (g_runtime.manual_expire_ms == 0U) ||
        (now_ms >= g_runtime.manual_expire_ms))
    {
        return 0U;
    }

    command->linear_mps = g_runtime.manual_linear_mps;
    command->angular_rps = g_runtime.manual_angular_rps;
    command->left_steps_per_s = 0.0f;
    command->right_steps_per_s = 0.0f;
    command->enabled = 1U;
    return 1U;
}

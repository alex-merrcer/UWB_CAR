#include "telemetry.h"

#include "app_config.h"
#include "encoder_feedback.h"
#include "gy95.h"
#include "mission_manager.h"
#include "safety_manager.h"
#include "stepper.h"
#include "usart2.h"

#define TELEMETRY_RX_HEADER             0x55U
#define TELEMETRY_TX_HEADER             0x5AU
#define TELEMETRY_FRAME_MAX_LEN         48U

#define TELEMETRY_CMD_PING              0x01U
#define TELEMETRY_CMD_STATUS_ONCE       0x02U
#define TELEMETRY_CMD_CAL_MODE          0x10U
#define TELEMETRY_CMD_ZERO_IMU          0x11U
#define TELEMETRY_CMD_RESET_ENCODER     0x12U
#define TELEMETRY_CMD_MANUAL_DRIVE      0x13U
#define TELEMETRY_CMD_SET_GEOMETRY      0x14U
#define TELEMETRY_CMD_SET_ENCODER_INV   0x15U
#define TELEMETRY_CMD_SET_WHEEL_PI      0x16U

#define TELEMETRY_RSP_ACK               0x81U
#define TELEMETRY_RSP_STATE             0x82U
#define TELEMETRY_RSP_MOTION            0x83U

typedef struct
{
    uint8_t calibration_mode;
    float manual_linear_mps;
    float manual_angular_rps;
    uint32_t manual_expire_ms;
    uint8_t state_frame_pending;
} TelemetryRuntime_t;

static volatile uint8_t g_frame_ready = 0U;
static volatile uint8_t g_frame_length = 0U;
static uint8_t g_frame_buffer[TELEMETRY_FRAME_MAX_LEN];
static uint8_t g_rx_buffer[TELEMETRY_FRAME_MAX_LEN];
static uint8_t g_rx_index = 0U;
static uint8_t g_expected_total = 0U;
static TelemetryRuntime_t g_runtime;
static uint32_t g_last_periodic_ms = 0U;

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

static void telemetry_send_ack(uint8_t command, uint8_t result)
{
    uint8_t payload[2];

    payload[0] = command;
    payload[1] = result;
    telemetry_send_frame(TELEMETRY_RSP_ACK, payload, 2U);
}

static void telemetry_reset_rx(void)
{
    g_rx_index = 0U;
    g_expected_total = 0U;
}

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

static uint16_t telemetry_safety_mask(const SafetyStatus *status)
{
    uint16_t mask = 0U;

    if (status == 0)
    {
        return 0U;
    }

    if (status->fault_active) mask |= 0x0001U;
    if (status->estop_latched) mask |= 0x0002U;
    if (status->uwb_timeout) mask |= 0x0004U;
    if (status->uwb_unreliable) mask |= 0x0008U;
    if (status->insufficient_anchors) mask |= 0x0010U;
    if (status->pose_invalid) mask |= 0x0020U;
    if (status->solve_invalid) mask |= 0x0040U;

    return mask;
}

static void telemetry_send_state(uint32_t now_ms, const TelemetrySnapshot_t *snapshot)
{
    uint8_t payload[14];
    uint16_t safety_mask = telemetry_safety_mask(snapshot->safety_status);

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
        if (!g_frame_ready && (telemetry_checksum(g_rx_buffer, (uint8_t)(g_expected_total - 1U)) == g_rx_buffer[g_expected_total - 1U]))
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

static void telemetry_handle_frame(uint32_t now_ms)
{
    uint8_t local_frame[TELEMETRY_FRAME_MAX_LEN];
    uint8_t frame_length;
    uint8_t command;
    uint8_t payload_len;
    uint8_t result = 0U;
    uint8_t index;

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
            result = 1U;
            break;

        case TELEMETRY_CMD_STATUS_ONCE:
            g_runtime.state_frame_pending = 1U;
            result = 1U;
            break;

        case TELEMETRY_CMD_CAL_MODE:
            if (payload_len >= 1U)
            {
                g_runtime.calibration_mode = local_frame[3] ? 1U : 0U;
                if (!g_runtime.calibration_mode)
                {
                    g_runtime.manual_linear_mps = 0.0f;
                    g_runtime.manual_angular_rps = 0.0f;
                    g_runtime.manual_expire_ms = 0U;
                }
                result = 1U;
            }
            break;

        case TELEMETRY_CMD_ZERO_IMU:
            gy95_zero_reference();
            result = 1U;
            break;

        case TELEMETRY_CMD_RESET_ENCODER:
            encoder_feedback_reset_counts();
            result = 1U;
            break;

        case TELEMETRY_CMD_MANUAL_DRIVE:
            if (payload_len >= 6U)
            {
                int16_t linear_mmps = (int16_t)(((uint16_t)local_frame[3] << 8) | local_frame[4]);
                int16_t angular_millirad = (int16_t)(((uint16_t)local_frame[5] << 8) | local_frame[6]);
                uint16_t hold_ms = (uint16_t)(((uint16_t)local_frame[7] << 8) | local_frame[8]);
                g_runtime.manual_linear_mps = ((float)linear_mmps) / 1000.0f;
                g_runtime.manual_angular_rps = ((float)angular_millirad) / 1000.0f;
                g_runtime.manual_expire_ms = now_ms + ((hold_ms != 0U) ? hold_ms : app_config_get()->manual_drive_timeout_ms);
                result = 1U;
            }
            break;

        case TELEMETRY_CMD_SET_GEOMETRY:
            if (payload_len >= 6U)
            {
                uint16_t wheel_radius_mm = (uint16_t)(((uint16_t)local_frame[3] << 8) | local_frame[4]);
                uint16_t track_width_mm = (uint16_t)(((uint16_t)local_frame[5] << 8) | local_frame[6]);
                uint16_t encoder_cpr = (uint16_t)(((uint16_t)local_frame[7] << 8) | local_frame[8]);
                app_config_set_geometry(wheel_radius_mm, track_width_mm, encoder_cpr);
                result = 1U;
            }
            break;

        case TELEMETRY_CMD_SET_ENCODER_INV:
            if (payload_len >= 2U)
            {
                app_config_set_encoder_reverse((int8_t)local_frame[3], (int8_t)local_frame[4]);
                result = 1U;
            }
            break;

        case TELEMETRY_CMD_SET_WHEEL_PI:
            if (payload_len >= 4U)
            {
                uint16_t kp_milli = (uint16_t)(((uint16_t)local_frame[3] << 8) | local_frame[4]);
                uint16_t ki_milli = (uint16_t)(((uint16_t)local_frame[5] << 8) | local_frame[6]);
                app_config_set_wheel_speed_pi(kp_milli, ki_milli);
                result = 1U;
            }
            break;

        default:
            break;
    }

    telemetry_send_ack(command, result);
}

void telemetry_process(uint32_t now_ms, const TelemetrySnapshot_t *snapshot)
{
    const AppConfig_t *config = app_config_get();

    if (g_frame_ready)
    {
        telemetry_handle_frame(now_ms);
    }

    if ((g_runtime.manual_expire_ms != 0U) && (now_ms >= g_runtime.manual_expire_ms))
    {
        g_runtime.manual_linear_mps = 0.0f;
        g_runtime.manual_angular_rps = 0.0f;
        g_runtime.manual_expire_ms = 0U;
    }

    if ((snapshot == 0) || ((g_last_periodic_ms != 0U) && ((now_ms - g_last_periodic_ms) < config->telemetry_period_ms) && !g_runtime.state_frame_pending))
    {
        return;
    }

    telemetry_send_state(now_ms, snapshot);
    telemetry_send_motion(snapshot);
    g_runtime.state_frame_pending = 0U;
    g_last_periodic_ms = now_ms;
}

uint8_t telemetry_is_calibration_mode(void)
{
    return g_runtime.calibration_mode;
}

uint8_t telemetry_get_manual_override(uint32_t now_ms, MotorSetpoint *command)
{
    if ((command == 0) || !g_runtime.calibration_mode || (g_runtime.manual_expire_ms == 0U) || (now_ms >= g_runtime.manual_expire_ms))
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

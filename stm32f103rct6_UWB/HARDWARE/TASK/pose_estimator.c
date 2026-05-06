#include "pose_estimator.h"

#include "sensor_data.h"
#include "uwb_can.h"

#define POSE_UPDATE_PERIOD_MS       20U
#define POSE_POSITION_ALPHA         0.35f
#define POSE_SPEED_ALPHA            0.25f
#define POSE_YAW_ALPHA              0.18f
#define POSE_JUMP_BASE_M            0.45f
#define POSE_JUMP_SPEED_MPS         1.50f
#define POSE_HOLD_VALID_MS          600U

static PoseEstimate g_pose;
static uint32_t g_last_process_ms = 0U;
static uint32_t g_last_position_ms = 0U;
static uint32_t g_last_yaw_ms = 0U;
static uint8_t g_yaw_filter_ready = 0U;
static float g_last_raw_yaw_deg = 0.0f;
static float g_yaw_unwrapped_deg = 0.0f;
static float g_yaw_filtered_unwrapped_deg = 0.0f;

static float pose_normalize_angle_deg(float angle_deg)
{
    while (angle_deg > 180.0f)
    {
        angle_deg -= 360.0f;
    }
    while (angle_deg < -180.0f)
    {
        angle_deg += 360.0f;
    }
    return angle_deg;
}

void pose_estimator_init(void)
{
    g_pose.x_m = 0.0f;
    g_pose.y_m = 0.0f;
    g_pose.yaw_deg = 0.0f;
    g_pose.raw_yaw_deg = 0.0f;
    g_pose.speed_mps = 0.0f;
    g_pose.yaw_rate_dps = 0.0f;
    g_pose.position_valid = 0U;
    g_pose.yaw_valid = 0U;
    g_pose.fresh = 0U;
    g_pose.update_time_ms = 0U;

    g_last_process_ms = 0U;
    g_last_position_ms = 0U;
    g_last_yaw_ms = 0U;
    g_yaw_filter_ready = 0U;
    g_last_raw_yaw_deg = 0.0f;
    g_yaw_unwrapped_deg = 0.0f;
    g_yaw_filtered_unwrapped_deg = 0.0f;
}

void pose_estimator_process(uint32_t now_ms)
{
    uint8_t has_new_pose = 0U;
    UwbPose uwb_pose;
    const SensorData_t *sensor = sensor_data_get();

    if ((g_last_process_ms != 0U) && ((now_ms - g_last_process_ms) < POSE_UPDATE_PERIOD_MS))
    {
        return;
    }

    has_new_pose = uwb_can_consume_fresh(&uwb_pose);
    if (!has_new_pose)
    {
        uwb_can_get_pose(&uwb_pose);
    }

    if (sensor->yaw_valid)
    {
        float raw_yaw_deg = pose_normalize_angle_deg(sensor->yaw_deg);

        if (!g_yaw_filter_ready)
        {
            g_last_raw_yaw_deg = raw_yaw_deg;
            g_yaw_unwrapped_deg = raw_yaw_deg;
            g_yaw_filtered_unwrapped_deg = raw_yaw_deg;
            g_yaw_filter_ready = 1U;
            g_pose.yaw_rate_dps = 0.0f;
        }
        else
        {
            float dt_s = (g_last_process_ms == 0U) ? 0.02f : ((float)(now_ms - g_last_process_ms) / 1000.0f);
            float raw_delta_deg = pose_normalize_angle_deg(raw_yaw_deg - g_last_raw_yaw_deg);
            float previous_filtered_deg = g_pose.yaw_deg;

            g_yaw_unwrapped_deg += raw_delta_deg;
            g_yaw_filtered_unwrapped_deg += POSE_YAW_ALPHA * (g_yaw_unwrapped_deg - g_yaw_filtered_unwrapped_deg);
            g_last_raw_yaw_deg = raw_yaw_deg;

            if (dt_s > 0.0f)
            {
                g_pose.yaw_rate_dps = pose_normalize_angle_deg(g_yaw_filtered_unwrapped_deg - previous_filtered_deg) / dt_s;
            }
            else
            {
                g_pose.yaw_rate_dps = 0.0f;
            }
        }

        g_pose.raw_yaw_deg = raw_yaw_deg;
        g_pose.yaw_deg = pose_normalize_angle_deg(g_yaw_filtered_unwrapped_deg);
        g_pose.yaw_valid = 1U;
        g_last_yaw_ms = now_ms;
    }
    else if ((g_last_yaw_ms == 0U) || ((now_ms - g_last_yaw_ms) > POSE_HOLD_VALID_MS))
    {
        g_pose.yaw_valid = 0U;
        g_pose.yaw_rate_dps = 0.0f;
    }

    g_pose.fresh = 0U;

    if (has_new_pose && uwb_pose.solve_ok && !uwb_pose.fault && (uwb_can_count_valid_anchors(uwb_pose.valid_mask) >= 3U))
    {
        float previous_x_m = g_pose.x_m;
        float previous_y_m = g_pose.y_m;
        float dt_s = (g_last_position_ms == 0U) ? 0.02f : ((float)(now_ms - g_last_position_ms) / 1000.0f);
        float max_jump_m = POSE_JUMP_BASE_M + (POSE_JUMP_SPEED_MPS * dt_s);
        float dx_m = uwb_pose.x_m - g_pose.x_m;
        float dy_m = uwb_pose.y_m - g_pose.y_m;
        float jump_m = sqrtf((dx_m * dx_m) + (dy_m * dy_m));

        if ((!g_pose.position_valid) || (jump_m <= max_jump_m) || (jump_m <= 0.08f))
        {
            if (!g_pose.position_valid)
            {
                g_pose.x_m = uwb_pose.x_m;
                g_pose.y_m = uwb_pose.y_m;
                g_pose.speed_mps = 0.0f;
            }
            else
            {
                float filtered_dx_m;
                float filtered_dy_m;
                float inst_speed_mps;

                g_pose.x_m += POSE_POSITION_ALPHA * (uwb_pose.x_m - g_pose.x_m);
                g_pose.y_m += POSE_POSITION_ALPHA * (uwb_pose.y_m - g_pose.y_m);

                filtered_dx_m = g_pose.x_m - previous_x_m;
                filtered_dy_m = g_pose.y_m - previous_y_m;
                inst_speed_mps = sqrtf((filtered_dx_m * filtered_dx_m) + (filtered_dy_m * filtered_dy_m));
                if (dt_s > 0.0f)
                {
                    inst_speed_mps /= dt_s;
                }
                else
                {
                    inst_speed_mps = 0.0f;
                }

                g_pose.speed_mps += POSE_SPEED_ALPHA * (inst_speed_mps - g_pose.speed_mps);
            }

            g_pose.position_valid = 1U;
            g_pose.fresh = 1U;
            g_last_position_ms = now_ms;
        }
    }
    else if ((g_last_position_ms == 0U) || ((now_ms - g_last_position_ms) > POSE_HOLD_VALID_MS) || uwb_pose.fault)
    {
        g_pose.position_valid = 0U;
        g_pose.speed_mps = 0.0f;
    }

    g_pose.update_time_ms = now_ms;
    g_last_process_ms = now_ms;
}

const PoseEstimate *pose_estimator_get_pose(void)
{
    return &g_pose;
}

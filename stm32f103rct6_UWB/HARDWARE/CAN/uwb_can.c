#include "uwb_can.h"
#include "app_config.h"
#include "delay.h"

/**
 * @file uwb_can.c
 * @brief UWB 定位 CAN 帧解析与缓存。
 *
 * 本模块接收 F4 侧通过 CAN 下发的 UWB 距离和坐标结果，
 * 并统一缓存成 `UwbPose` 结构给控制链后续模块使用。
 */

#define CAN_ID_UWB_DIST      0x100U
#define CAN_ID_UWB_LOC       0x101U
static volatile UwbPose g_uwb_pose;

static void uwb_can_reset_pose(volatile UwbPose *pose)
{
    uint8_t index;

    for (index = 0U; index < UWB_ANCHOR_COUNT; ++index)
    {
        pose->dist_mm[index] = -1;
    }

    pose->x_m = 0.0f;
    pose->y_m = 0.0f;
    pose->valid_mask = 0U;
    pose->solve_ok = 0U;
    pose->seq = 0U;
    pose->tag_addr = 0U;
    pose->rx_time_ms = 0U;
    pose->fresh = 0U;
    pose->stale = 1U;
    pose->fault = 0U;
}

static void uwb_can_copy_pose(UwbPose *pose)
{
    uint8_t index;

    for (index = 0U; index < UWB_ANCHOR_COUNT; ++index)
    {
        pose->dist_mm[index] = g_uwb_pose.dist_mm[index];
    }

    pose->x_m = g_uwb_pose.x_m;
    pose->y_m = g_uwb_pose.y_m;
    pose->valid_mask = g_uwb_pose.valid_mask;
    pose->solve_ok = g_uwb_pose.solve_ok;
    pose->seq = g_uwb_pose.seq;
    pose->tag_addr = g_uwb_pose.tag_addr;
    pose->rx_time_ms = g_uwb_pose.rx_time_ms;
    pose->fresh = g_uwb_pose.fresh;
    pose->stale = g_uwb_pose.stale;
    pose->fault = g_uwb_pose.fault;
}

void uwb_can_init(void)
{
    INTX_DISABLE();
    uwb_can_reset_pose(&g_uwb_pose);
    INTX_ENABLE();
}

void uwb_can_process(uint32_t now_ms)
{
    const AppConfig_t *config = app_config_get();

    INTX_DISABLE();

    /* 未收到定位帧前，一直认为数据处于陈旧状态。 */
    if (g_uwb_pose.rx_time_ms == 0U)
    {
        g_uwb_pose.stale = 1U;
        INTX_ENABLE();
        return;
    }

    /* 根据时间戳判断数据是否过期或已经故障。 */
    g_uwb_pose.stale = ((now_ms - g_uwb_pose.rx_time_ms) > config->uwb_stale_timeout_ms) ? 1U : 0U;
    g_uwb_pose.fault = ((now_ms - g_uwb_pose.rx_time_ms) > config->uwb_fault_timeout_ms) ? 1U : 0U;

    INTX_ENABLE();
}

void uwb_can_rx_frame(uint32_t std_id, const uint8_t *data, uint8_t dlc)
{
    if (data == 0)
    {
        return;
    }

    if ((std_id == CAN_ID_UWB_DIST) && (dlc >= 8U))
    {
        /* 距离帧格式：4 个 16 位有符号距离值，单位 mm。 */
        INTX_DISABLE();
        g_uwb_pose.dist_mm[0] = (int16_t)(((uint16_t)data[0] << 8) | data[1]);
        g_uwb_pose.dist_mm[1] = (int16_t)(((uint16_t)data[2] << 8) | data[3]);
        g_uwb_pose.dist_mm[2] = (int16_t)(((uint16_t)data[4] << 8) | data[5]);
        g_uwb_pose.dist_mm[3] = (int16_t)(((uint16_t)data[6] << 8) | data[7]);
        INTX_ENABLE();
    }
    else if ((std_id == CAN_ID_UWB_LOC) && (dlc >= 7U))
    {
        int16_t x_cm = (int16_t)(((uint16_t)data[2] << 8) | data[3]);
        int16_t y_cm = (int16_t)(((uint16_t)data[4] << 8) | data[5]);
        uint8_t flags = data[6];

        /* 定位帧格式：标签地址 + 有效掩码 + 坐标 + 求解标志 + 可选序号。 */
        INTX_DISABLE();
        g_uwb_pose.tag_addr = data[0];
        g_uwb_pose.valid_mask = data[1];
        g_uwb_pose.x_m = ((float)x_cm) / 100.0f;
        g_uwb_pose.y_m = ((float)y_cm) / 100.0f;
        g_uwb_pose.solve_ok = (flags & 0x01U) ? 1U : 0U;
        g_uwb_pose.seq = (dlc >= 8U) ? data[7] : (uint8_t)(g_uwb_pose.seq + 1U);
        g_uwb_pose.rx_time_ms = millis();
        g_uwb_pose.fresh = 1U;
        g_uwb_pose.stale = 0U;
        g_uwb_pose.fault = 0U;
        INTX_ENABLE();
    }
}

void uwb_can_get_pose(UwbPose *pose)
{
    if (pose == 0)
    {
        return;
    }

    INTX_DISABLE();
    uwb_can_copy_pose(pose);
    INTX_ENABLE();
}

uint8_t uwb_can_consume_fresh(UwbPose *pose)
{
    uint8_t was_fresh;

    INTX_DISABLE();
    was_fresh = g_uwb_pose.fresh;
    if (pose != 0)
    {
        uwb_can_copy_pose(pose);
    }
    g_uwb_pose.fresh = 0U;
    INTX_ENABLE();

    return was_fresh;
}

uint8_t uwb_can_count_valid_anchors(uint8_t valid_mask)
{
    uint8_t count = 0U;
    uint8_t index;

    for (index = 0U; index < UWB_ANCHOR_COUNT; ++index)
    {
        if ((valid_mask & (1U << index)) != 0U)
        {
            count++;
        }
    }

    return count;
}

/*
 * ============================================================================
 * 文件名：wireless.c
 * ============================================================================
 * 【文件功能】无线导航命令解析实现
 * 【在系统中的角色】
 *   UART4 接收中断逐字节调用 wireless_rx_byte()，通过帧状态机组装完整帧。
 *   主循环调用 wireless_process() 解析帧内容，生成 NavCommand。
 *   mission_manager 通过 wireless_fetch_command() 消费命令。
 * 【帧格式详解】
 *   [0xAA] [LEN] [CMD] [PAYLOAD...] [CHK]
 *   - 帧头 0xAA：同步标识
 *   - LEN：负载长度 = 帧总长 - 3（帧头+LEN+CHK 各占 1 字节）
 *   - CMD：命令 ID（见 NavCommandType 枚举）
 *   - CHK：累加和校验 = sum(帧头..倒数第二字节) & 0xFF
 * 【命令协议】
 *   SET_TARGET(0x01)：LEN=6, [x_hi][x_lo][y_hi][y_lo]（坐标，cm，有符号）
 *   EMERGENCY_STOP(0x02)：LEN=2, 无负载
 *   RETURN_ORIGIN(0x03)：LEN=2, 无负载
 *   SET_ROUTE(0x04)：LEN=3+4*N, [N][x1_hi][x1_lo][y1_hi][y1_lo]...（N 个航点）
 * 【并发安全】
 *   wireless_rx_byte() 在中断中调用，wireless_process() 在主循环调用。
 *   通过 g_frame_ready 标志和 INTX_DISABLE/ENABLE 保护共享数据。
 * ============================================================================
 */
#include "wireless.h"

/* 帧协议常量 */
#define WIRELESS_FRAME_HEADER  0xAAU   /* 帧头标识 */
#define WIRELESS_FRAME_MAX_LEN 40U     /* 最大帧长度（含帧头、LEN、CHK） */

/*
 * 【变量】帧解析状态
 * 【说明】
 *   g_frame_ready    — 帧就绪标志（中断写 1，主循环清 0）
 *   g_frame_length   — 已就绪帧的长度
 *   g_frame_buffer   — 已就绪帧的副本（供主循环安全读取）
 *   g_rx_buffer      — 接收组装缓冲区（中断侧使用）
 *   g_rx_index       — 当前接收字节索引
 *   g_expected_total — 期望的帧总长度（由 LEN 字段推算）
 *   g_pending_command — 最新解析出的待消费命令
 */
static volatile uint8_t g_frame_ready = 0U;
static volatile uint8_t g_frame_length = 0U;
static uint8_t g_frame_buffer[WIRELESS_FRAME_MAX_LEN];
static uint8_t g_rx_buffer[WIRELESS_FRAME_MAX_LEN];
static uint8_t g_rx_index = 0U;
static uint8_t g_expected_total = 0U;
static NavCommand g_pending_command;

/*
 * 【函数】wireless_checksum_ok
 * 【功能】校验一帧的累加和
 * 【算法】从帧头累加到倒数第二字节，与最后一字节（校验字节）比较
 * 【参数】frame — 帧数据，total_length — 帧总长度
 * 【返回】1=校验通过，0=校验失败
 */
static uint8_t wireless_checksum_ok(const uint8_t *frame, uint8_t total_length)
{
    uint8_t index;
    uint8_t checksum = 0U;

    /* 累加除校验字节外的所有字节 */
    for (index = 0U; index < (uint8_t)(total_length - 1U); ++index)
    {
        checksum = (uint8_t)(checksum + frame[index]);
    }

    return (checksum == frame[total_length - 1U]) ? 1U : 0U;
}

/*
 * 【函数】wireless_reset_rx
 * 【功能】清空接收状态机，重置索引和期望长度
 */
static void wireless_reset_rx(void)
{
    g_rx_index = 0U;
    g_expected_total = 0U;
}

/*
 * 【函数】wireless_set_single_route
 * 【功能】生成单航点导航命令
 * 【参数】
 *   command — 目标 NavCommand 结构体
 *   x_m, y_m — 航点坐标（米）
 *   now_ms — 当前时间戳
 *   type — 命令类型（SET_TARGET 或 RETURN_ORIGIN）
 */
static void wireless_set_single_route(NavCommand *command, float x_m, float y_m, uint32_t now_ms, NavCommandType type)
{
    command->type = type;
    command->route.points[0].x_m = x_m;
    command->route.points[0].y_m = y_m;
    command->route.count = 1U;        /* 单航点 */
    command->route.index = 0U;        /* 从第 0 个开始 */
    command->route.active = 1U;       /* 标记航线有效 */
    command->route.updated_at_ms = now_ms;
    command->valid = 1U;              /* 命令有效 */
    command->rx_time_ms = now_ms;
}

/*
 * 【函数】wireless_init
 * 【功能】初始化无线接收模块
 * 【说明】清零所有接收状态和待消费命令
 */
void wireless_init(void)
{
    g_frame_ready = 0U;
    g_frame_length = 0U;
    wireless_reset_rx();

    /* 待消费命令初始化为无效状态 */
    g_pending_command.type = NAV_CMD_NONE;
    g_pending_command.route.count = 0U;
    g_pending_command.route.index = 0U;
    g_pending_command.route.active = 0U;
    g_pending_command.route.updated_at_ms = 0U;
    g_pending_command.valid = 0U;
    g_pending_command.rx_time_ms = 0U;
}

/*
 * 【函数】wireless_rx_byte
 * 【功能】逐字节接收状态机（UART4 RX 中断调用）
 * 【状态机逻辑】
 *   阶段 0 — 等待帧头 0xAA
 *   阶段 1 — 接收 LEN 字段，计算帧总长 = LEN + 2（帧头+LEN+CHK 中 LEN 外还有 2 字节）
 *   阶段 2+ — 接收剩余字节直到达到帧总长
 *   帧接收完成 → 校验 → 复制到 g_frame_buffer → 置 g_frame_ready 标志
 * 【参数】data — UART4 接收到的单字节
 */
void wireless_rx_byte(uint8_t data)
{
    /* 阶段 0：等待帧头 0xAA */
    if (g_rx_index == 0U)
    {
        if (data == WIRELESS_FRAME_HEADER)
        {
            g_rx_buffer[g_rx_index++] = data;
        }
        return;   /* 非帧头字节直接丢弃 */
    }

    /* 阶段 1：接收 LEN 字段，计算帧总长 */
    if (g_rx_index == 1U)
    {
        /* LEN 合法性检查：至少 2 字节（CMD+CHK），且不超过缓冲区 */
        if ((data < 2U) || ((uint8_t)(data + 2U) > WIRELESS_FRAME_MAX_LEN))
        {
            wireless_reset_rx();   /* LEN 非法，重置状态机 */
            return;
        }

        g_rx_buffer[g_rx_index++] = data;
        /* 帧总长 = 帧头(1) + LEN(1) + 负载(LEN) = LEN + 2 */
        g_expected_total = (uint8_t)(data + 2U);
        return;
    }

    /* 阶段 2+：接收后续字节 */
    if (g_rx_index < WIRELESS_FRAME_MAX_LEN)
    {
        g_rx_buffer[g_rx_index++] = data;
    }
    else
    {
        wireless_reset_rx();   /* 溢出保护 */
        return;
    }

    /* 帧接收完成：达到期望长度后校验并缓存 */
    if ((g_expected_total != 0U) && (g_rx_index >= g_expected_total))
    {
        /* 仅当上一帧已被主循环消费（g_frame_ready==0）且校验通过时才缓存 */
        if (!g_frame_ready && wireless_checksum_ok(g_rx_buffer, g_expected_total))
        {
            uint8_t index;

            /* 复制到帧缓冲区（供主循环安全读取） */
            for (index = 0U; index < g_expected_total; ++index)
            {
                g_frame_buffer[index] = g_rx_buffer[index];
            }
            g_frame_length = g_expected_total;
            g_frame_ready = 1U;   /* 通知主循环有新帧待解析 */
        }

        wireless_reset_rx();   /* 无论成功与否都重置状态机 */
    }
}

/*
 * 【函数】wireless_process
 * 【功能】帧解析与命令生成（主循环周期调用）
 * 【参数】now_ms — 当前系统时间（毫秒）
 * 【执行逻辑】
 *   1. 检查 g_frame_ready 标志
 *   2. 关中断，复制帧数据到本地，清零就绪标志
 *   3. 根据 CMD 字段解析不同命令：
 *      - SET_TARGET：解析 2 字节坐标（cm→m），生成单航点命令
 *      - EMERGENCY_STOP：直接标记急停
 *      - RETURN_ORIGIN：生成返回原点命令（坐标 0,0）
 *      - SET_ROUTE：解析 N 个航点（每个 4 字节）
 *   4. 结果存入 g_pending_command
 */
void wireless_process(uint32_t now_ms)
{
    uint8_t local_frame[WIRELESS_FRAME_MAX_LEN];
    uint8_t frame_length;
    uint8_t length_field;
    uint8_t command_id;
    uint8_t index;

    /* 无新帧则直接返回 */
    if (!g_frame_ready)
    {
        return;
    }

    /* 关中断，安全复制帧数据到本地 */
    INTX_DISABLE();
    frame_length = g_frame_length;
    for (index = 0U; index < frame_length; ++index)
    {
        local_frame[index] = g_frame_buffer[index];
    }
    g_frame_ready = 0U;    /* 清就绪标志，允许中断接收下一帧 */
    g_frame_length = 0U;
    INTX_ENABLE();

    /* 基本帧格式校验 */
    if ((frame_length < 4U) || (local_frame[0] != WIRELESS_FRAME_HEADER))
    {
        return;
    }

    length_field = local_frame[1];
    command_id = local_frame[2];

    /* 清空上一条命令，准备解析新命令 */
    g_pending_command.valid = 0U;
    g_pending_command.route.count = 0U;
    g_pending_command.route.index = 0U;
    g_pending_command.route.active = 0U;
    g_pending_command.route.updated_at_ms = 0U;
    g_pending_command.rx_time_ms = now_ms;
    g_pending_command.type = NAV_CMD_NONE;

    /* ---- 命令解析 ---- */

    if ((command_id == NAV_CMD_SET_TARGET) && (length_field == 6U))
    {
        /*
         * 单点导航命令：LEN=6
         * 负载：[x_hi][x_lo][y_hi][y_lo]（4 字节，有符号 cm 值）
         * 转换：cm → m（除以 100.0）
         */
        int16_t x_cm = (int16_t)(((uint16_t)local_frame[3] << 8) | local_frame[4]);
        int16_t y_cm = (int16_t)(((uint16_t)local_frame[5] << 8) | local_frame[6]);
        wireless_set_single_route(&g_pending_command, ((float)x_cm) / 100.0f, ((float)y_cm) / 100.0f, now_ms, NAV_CMD_SET_TARGET);
    }
    else if ((command_id == NAV_CMD_EMERGENCY_STOP) && (length_field == 2U))
    {
        /* 急停命令：LEN=2，无负载 */
        g_pending_command.type = NAV_CMD_EMERGENCY_STOP;
        g_pending_command.valid = 1U;
    }
    else if ((command_id == NAV_CMD_RETURN_ORIGIN) && (length_field == 2U))
    {
        /* 返回原点命令：LEN=2，目标坐标 (0, 0) */
        wireless_set_single_route(&g_pending_command, 0.0f, 0.0f, now_ms, NAV_CMD_RETURN_ORIGIN);
    }
    else if ((command_id == NAV_CMD_SET_ROUTE) && (length_field >= 7U))
    {
        /*
         * 多点航线下发命令：LEN = 3 + 4×N
         * 负载：[N][x1_hi][x1_lo][y1_hi][y1_lo]...[xN_hi][xN_lo][yN_hi][yN_lo]
         * N = 航点数量，每个航点 4 字节（有符号 cm）
         */
        uint8_t point_count = local_frame[3];
        uint8_t expected_length = (uint8_t)(3U + (4U * point_count));

        /* 校验航点数量和帧长度是否匹配 */
        if ((point_count != 0U) && (point_count <= MISSION_MAX_WAYPOINTS) && (length_field == expected_length))
        {
            g_pending_command.type = NAV_CMD_SET_ROUTE;
            g_pending_command.route.count = point_count;
            g_pending_command.route.index = 0U;         /* 从第 0 个航点开始 */
            g_pending_command.route.active = 1U;
            g_pending_command.route.updated_at_ms = now_ms;
            g_pending_command.valid = 1U;

            /* 逐个解析航点坐标 */
            for (index = 0U; index < point_count; ++index)
            {
                uint8_t offset = (uint8_t)(4U + (index * 4U));
                int16_t x_cm = (int16_t)(((uint16_t)local_frame[offset] << 8) | local_frame[offset + 1U]);
                int16_t y_cm = (int16_t)(((uint16_t)local_frame[offset + 2U] << 8) | local_frame[offset + 3U]);

                g_pending_command.route.points[index].x_m = ((float)x_cm) / 100.0f;
                g_pending_command.route.points[index].y_m = ((float)y_cm) / 100.0f;
            }
        }
    }
}

/*
 * 【函数】wireless_fetch_command
 * 【功能】消费最新解析出的无线命令（读后清除）
 * 【参数】command — 输出参数，存放命令内容
 * 【返回】1=成功获取命令，0=无可用命令或参数无效
 * 【说明】使用关中断保护，防止与 wireless_process 并发访问
 */
uint8_t wireless_fetch_command(NavCommand *command)
{
    /* 参数检查：指针为空或无有效命令 */
    if ((command == 0) || !g_pending_command.valid)
    {
        return 0U;
    }

    /* 关中断，安全读取并清除命令 */
    INTX_DISABLE();
    *command = g_pending_command;
    g_pending_command.valid = 0U;   /* 标记为已消费 */
    INTX_ENABLE();

    return 1U;
}

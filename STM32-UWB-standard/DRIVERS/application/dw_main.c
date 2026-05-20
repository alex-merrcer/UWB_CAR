/*
 * ============================================================================
 * 文件名：dw_main.c
 * ============================================================================
 * 【文件功能】UWB 测距系统主程序入口，串联所有模块实现完整的测距→定位→输出流程
 * 【在系统中的角色】
 *   本文件是整个 UWB 模块的"总指挥"，被 USER/main.c 调用
 *   它将以下模块串联起来：
 *   - DW1000 驱动（SPI 通信、中断处理）
 *   - TWR 测距（instance_tag.c / instance_anch.c）
 *   - 卡尔曼滤波（kalman.c）
 *   - 三边定位（trilateration.c）
 *   - CAN 总线输出（can.c）
 * 【核心函数】
 *   1. dw_main()              — 主循环入口，初始化后进入 while(1) 循环
 *   2. inittestapplication()  — 初始化 DW1000（读取拨码开关、配置信道和角色）
 *   3. addressconfigure()     — 根据拨码开关设置设备地址
 *   4. decarangingmode()      — 根据拨码开关选择通信模式（信道+速率）
 * 【主循环数据流（while(1)）】
 *   1. tag_run() / anch_run()    → 驱动 TWR 状态机
 *   2. instance_newrange()       → 检查是否有新的测距结果
 *   3. kalman_filter()           → 对距离值做卡尔曼滤波（可选）
 *   4. GetLocation()             → 三边定位计算标签坐标
 *   5. CAN1_SendData(0x100)      → 通过 CAN 发送 4 个基站距离
 *   6. CAN1_SendData(0x101)      → 通过 CAN 发送标签坐标
 * ============================================================================
 */
#include "compiler.h"
#include "port.h"
#include "instance.h"
#include "deca_types.h"
#include "deca_spi.h"
#include "iwdg.h"
#include "can.h"

#include "led.h"
#include "kalman.h"
#include "trilateration.h"

#include "ssd1306.h"

#include <stdio.h>
#include <string.h>

uint32 inittestapplication(uint8 s1switch);

volatile uint8_t s1switch = 0;
static uint8_t g_uwb_can_seq = 0;
uint8_t instance_devaddr = 0;
uint8_t dr_mode = 0;
uint8_t tagaddr, ancaddr;
uint8_t instance_mode = ANCHOR;

#define LCD_BUFF_LEN (20)
char lcd_data[LCD_BUFF_LEN];
uint8_t max_tag_num = MAX_TAG_110K;

extern dwt_rxdiag_t rx_diag;

/* CAN ID definitions for UWB data */
#define CAN_ID_UWB_DIST    0x100
#define CAN_ID_UWB_LOC     0x101

instanceConfig_t chConfig[4] = {
    { .channelNumber = 2, .preambleCode = 4, .pulseRepFreq = DWT_PRF_16M,
      .dataRate = DWT_BR_110K, .preambleLen = DWT_PLEN_1024, .pacSize = DWT_PAC32,
      .nsSFD = 1, .sfdTO = (1025 + 64 - 32) },
    { .channelNumber = 2, .preambleCode = 4, .pulseRepFreq = DWT_PRF_16M,
      .dataRate = DWT_BR_6M8, .preambleLen = DWT_PLEN_128, .pacSize = DWT_PAC8,
      .nsSFD = 0, .sfdTO = (129 + 8 - 8) },
    { .channelNumber = 5, .preambleCode = 3, .pulseRepFreq = DWT_PRF_16M,
      .dataRate = DWT_BR_110K, .preambleLen = DWT_PLEN_1024, .pacSize = DWT_PAC32,
      .nsSFD = 1, .sfdTO = (1025 + 64 - 32) },
    { .channelNumber = 5, .preambleCode = 3, .pulseRepFreq = DWT_PRF_16M,
      .dataRate = DWT_BR_6M8, .preambleLen = DWT_PLEN_128, .pacSize = DWT_PAC8,
      .nsSFD = 0, .sfdTO = (129 + 8 - 8) }
};

#if (MAX_ANCHOR_LIST_SIZE == 4)
#define SLOT_TIME_110K 28
#define SLOT_TIME_6M8 10
#elif (MAX_ANCHOR_LIST_SIZE == 8)
#define SLOT_TIME_110K 45
#define SLOT_TIME_6M8 15
#endif

sfConfig_t sfConfig[4] = {
    { .slotDuration_ms = (SLOT_TIME_110K), .numSlots = (MAX_TAG_110K),
      .sfPeriod_ms = (MAX_TAG_110K * SLOT_TIME_110K), .tagPeriod_ms = (MAX_TAG_110K * SLOT_TIME_110K),
#if (MAX_ANCHOR_LIST_SIZE == 4)
      .pollTxToFinalTxDly_us = (20000)
#else
      .pollTxToFinalTxDly_us = (35000)
#endif
    },
    { .slotDuration_ms = (SLOT_TIME_6M8), .numSlots = (MAX_TAG_68M),
      .sfPeriod_ms = (MAX_TAG_68M * SLOT_TIME_6M8), .tagPeriod_ms = (MAX_TAG_68M * SLOT_TIME_6M8),
#if (MAX_ANCHOR_LIST_SIZE == 4)
      .pollTxToFinalTxDly_us = (2500)
#else
      .pollTxToFinalTxDly_us = (5000)
#endif
    },
    { .slotDuration_ms = (SLOT_TIME_110K), .numSlots = (MAX_TAG_110K),
      .sfPeriod_ms = (MAX_TAG_110K * SLOT_TIME_110K), .tagPeriod_ms = (MAX_TAG_110K * SLOT_TIME_110K),
#if (MAX_ANCHOR_LIST_SIZE == 4)
      .pollTxToFinalTxDly_us = (20000)
#else
      .pollTxToFinalTxDly_us = (35000)
#endif
    },
    { .slotDuration_ms = (SLOT_TIME_6M8), .numSlots = (MAX_TAG_68M),
      .sfPeriod_ms = (MAX_TAG_68M * SLOT_TIME_6M8), .tagPeriod_ms = (MAX_TAG_68M * SLOT_TIME_6M8),
#if (MAX_ANCHOR_LIST_SIZE == 4)
      .pollTxToFinalTxDly_us = (2500)
#else
      .pollTxToFinalTxDly_us = (5000)
#endif
    }
};

/*
 * 【函数】addressconfigure
 * 【功能】根据拨码开关配置设备的 16 位短地址
 * 【参数】s1switch - 拨码开关状态，mode - TAG 或 ANCHOR
 * 【地址规则】
 *   - 基站地址 = 0x8000 | 设备编号（如 A0=0x8000, A1=0x8001）
 *   - 标签地址 = 设备编号（如 T0=0x0000, T1=0x0001）
 */
void addressconfigure(uint8 s1switch, uint8 mode)
{
    uint16 instAddress;
    instance_devaddr = (((s1switch & SWS1_A1A_MODE) << 2) + (s1switch & SWS1_A2A_MODE) + ((s1switch & SWS1_A3A_MODE) >> 2)) >> 4;
    if (mode == ANCHOR)
        instAddress = GATEWAY_ANCHOR_ADDR | instance_devaddr;
    else
        instAddress = instance_devaddr;
    instance_set_16bit_address(instAddress);
}

/*
 * 【函数】decarangingmode
 * 【功能】根据拨码开关选择通信模式
 * 【返回】0=CH2+110K, 1=CH5+110K, 2=CH2+6.8M, 3=CH5+6.8M
 */
int decarangingmode(uint8 s1switch)
{
    int mode = 0;
    if (s1switch & SWS1_SHF_MODE) mode = 1;
    if (s1switch & SWS1_CHA_MODE) mode = mode + 2;
    return mode;
}

/*
 * 【函数】inittestapplication
 * 【功能】初始化 DW1000 和测距应用
 * 【步骤】
 *   1. 读取 DW1000 设备 ID（验证芯片存在）
 *   2. 判断角色（拨码开关决定 TAG 或 ANCHOR）
 *   3. 调用 instance_init() 初始化 DW1000
 *   4. 配置地址和通信模式
 *   5. 调用 instance_config() 配置信道、速率、功率
 * 【返回】设备 ID，失败返回 -1
 */
uint32 inittestapplication(uint8 s1switch)
{
    uint32 devID;
    int result;

    devID = instance_readdeviceid();
    if (DWT_DEVICE_ID != devID)
    {
        port_wakeup_dw1000();
        devID = instance_readdeviceid();
        if (DWT_DEVICE_ID != devID) return (uint32)-1;
        dwt_softreset();
    }
    reset_DW1000();

    if ((s1switch & SWS1_ANC_MODE) == 0)
        instance_mode = TAG;
    else
        instance_mode = ANCHOR;

    result = instance_init(instance_mode);
    if (0 > result) return (uint32)-1;

    port_set_dw1000_fastrate();
    devID = instance_readdeviceid();
    if (DWT_DEVICE_ID != devID) return (uint32)-1;

    addressconfigure(s1switch, instance_mode);
    dr_mode = decarangingmode(s1switch);
    instance_config(&chConfig[dr_mode], &sfConfig[dr_mode], s1switch);
    if (dr_mode == 1)
        max_tag_num = MAX_TAG_68M;
    else
        max_tag_num = MAX_TAG_110K;

#ifdef ULM1
    if (s1switch & SWS1_CHA_MODE)
        LCD_DISPLAY(8, 1, "C5");
    else
        LCD_DISPLAY(8, 1, "C2");
#if (MAX_ANCHOR_LIST_SIZE == 4)
    LCD_DISPLAY(5, 1, "4A-");
#elif (MAX_ANCHOR_LIST_SIZE == 8)
    LCD_DISPLAY(5, 1, "8A-");
#endif
#endif

    return devID;
}

#ifdef ULM1
void setLCDline(uint8 s1switch)
{
    int role = instance_get_role();
    sprintf((char *)&lcd_data[0], "%s%s%s",
            (s1switch & SWS1_KAM_MODE) ? "K-" : "  ",
            (s1switch & SWS1_SHF_MODE) ? "F-" : "L-",
            (s1switch & SWS1_HPR_MODE) ? "30dB" : "20dB");
    LCD_DISPLAY(2, 4, lcd_data);
    tagaddr = instance_devaddr;
    ancaddr = instance_devaddr;

    if (role == TAG)
    {
#if (DISCOVERY == 1)
        sprintf((char *)&lcd_data[0], "D-Tag:%d", tagaddr);
        if (tagaddr < 10) LCD_DISPLAY(3, 3, lcd_data);
        else LCD_DISPLAY(2, 3, lcd_data);
#else
        sprintf((char *)&lcd_data[0], "Tag:%d", tagaddr);
        if (tagaddr < 10) LCD_DISPLAY(5, 3, lcd_data);
        else LCD_DISPLAY(4, 3, lcd_data);
#endif
    }
    else if (role == ANCHOR)
    {
#if (DISCOVERY == 1)
        sprintf((char *)&lcd_data[0], "D-Anc:%d", ancaddr);
        LCD_DISPLAY(3, 3, lcd_data);
#else
        sprintf((char *)&lcd_data[0], "Anc:%d", ancaddr);
        LCD_DISPLAY(5, 3, lcd_data);
#endif
    }
}
#endif

int dw_main(void)
{
    int rx = 0;
#ifdef ULM1
    int toggle = 0;
    uint64_t printLCDTWRReports = 0;
#endif
    uint8_t A0_count = 0, A1_count = 0, A2_count = 0, A3_count = 0;
#if (MAX_ANCHOR_LIST_SIZE == 8)
    uint8_t A4_count = 0, A5_count = 0, A6_count = 0, A7_count = 0;
#endif

    port_DisableEXT_IRQ();

    s1switch = switch_is_on(SW_1) | switch_is_on(SW_2) << 1 |
               switch_is_on(SW_3) << 2 | switch_is_on(SW_4) << 3 |
               switch_is_on(SW_5) << 4 | switch_is_on(SW_6) << 5 |
               switch_is_on(SW_7) << 6 | switch_is_on(SW_8) << 7;

    LCD_DISPLAY(1, 1, SOFTWARE_VER);
    LED_Off(LED_ALL);

    if (inittestapplication(s1switch) == (uint32)-1)
    {
        LED_On(LED_ALL);
#ifdef ULM1
        memset(lcd_data, ' ', LCD_BUFF_LEN);
        memcpy(lcd_data, "  ERROR  ", 9);
        LCD_DISPLAY(1, 2, lcd_data);
        memcpy(lcd_data, "INIT FAIL", 9);
        LCD_DISPLAY(1, 3, lcd_data);
#endif
        return 0;
    }

    kalman_filter_Init();
    LED_Off(LED_ALL);

#if defined(LD150) || defined(LD600)
    if (s1switch & SWS1_HPR_MODE)
        LED_On(LED1);
#endif

#ifdef ULM1
    memset(lcd_data, ' ', LCD_BUFF_LEN);
    setLCDline(s1switch);
#endif
    port_EnableEXT_IRQ();

    /*
     * ===== 主循环 =====
     * 每轮循环做以下事情：
     * 1. 喂看门狗
     * 2. 运行 TWR 状态机（tag_run 或 anch_run）
     * 3. 检查超时（如果发送后长时间没有响应，强制恢复）
     * 4. 检查是否有新的测距结果
     * 5. 如果有新结果：滤波 → 定位 → CAN 输出
     */
    while (1)
    {
        IWDG_Feed();  /* 喂独立看门狗，防止系统复位 */

        instance_data_t *inst = instance_get_local_structure_ptr();
        int monitor_local = inst->monitor;
        int txdiff = (portGetTickCnt() - inst->timeofTx);
        instance_mode = instance_get_role();

        if (instance_mode == TAG)
            tag_run();
        else
            anch_run();

        if ((monitor_local == 1) && (txdiff > inst->slotDuration_ms))
        {
            inst->wait4ack = 0;
            if (instance_mode == TAG)
                tag_process_rx_timeout(inst);
            else
            {
                dwt_forcetrxoff();
                inst->AppState = TA_RXE_WAIT;
            }
            inst->monitor = 0;
        }

        /* 检查是否有新的测距结果 */
        rx = instance_newrange();
        if (rx != TOF_REPORT_NUL)
        {
            int taddr;
            int valid;

            taddr = instance_newrangetagadd() & 0xff;

#ifdef ULM1
            if ((s1switch & SWS1_ANC_MODE) == 0)
            {
                if (printLCDTWRReports + 2000 <= portGetTickCnt())
                {
                    if (instance_mode == ANCHOR)
                    {
                        int b = 0;
                        double rangetotag = instance_get_tagdist(toggle);
                        while (((int)(rangetotag * 1000)) == 0)
                        {
                            if (b > (max_tag_num - 1)) break;
                            toggle++;
                            if (toggle >= max_tag_num) toggle = 0;
                            rangetotag = instance_get_tagdist(toggle);
                            b++;
                        }
                        sprintf((char *)&lcd_data[0], "T%d:%3.2f m ", toggle, rangetotag);
                        LCD_DISPLAY(1, 2, lcd_data);
                        toggle++;
                        if (toggle >= max_tag_num) toggle = 0;
                    }
                    else if (instance_mode == TAG)
                    {
                        sprintf((char *)&lcd_data[0], "A%d:%3.2f m ", toggle, instance_get_idist(toggle));
                        LCD_DISPLAY(1, 2, lcd_data);
                        toggle++;
                        if (toggle >= MAX_ANCHOR_LIST_SIZE) toggle = 0;
                    }
                    printLCDTWRReports = portGetTickCnt();
                }
            }
#endif

            valid = instance_validranges();

            if (rx == TOF_REPORT_T2A)
            {
                int ANC_DIST[MAX_ANCHOR_LIST_SIZE] = {0};
                for (int i = 0; i < MAX_ANCHOR_LIST_SIZE; i++)
                    ANC_DIST[i] = instance_get_idist_mm(i);

                int temp_valid = valid;
                for (int i = 0; i < MAX_ANCHOR_LIST_SIZE; i++)
                {
                    if ((temp_valid & 0x01) == 0x00)
                        ANC_DIST[i] = -1;
                    temp_valid = temp_valid >> 1;
                }

                if (s1switch & SWS1_KAM_MODE)
                {
                    if (ANC_DIST[0] > 0) { if (A0_count > 20) ANC_DIST[0] = kalman_filter(ANC_DIST[0], 0); else kalman_filter(ANC_DIST[0], 0); }
                    if (ANC_DIST[1] > 0) { if (A1_count > 20) ANC_DIST[1] = kalman_filter(ANC_DIST[1], 1); else kalman_filter(ANC_DIST[1], 1); }
                    if (ANC_DIST[2] > 0) { if (A2_count > 20) ANC_DIST[2] = kalman_filter(ANC_DIST[2], 2); else kalman_filter(ANC_DIST[2], 2); }
                    if (ANC_DIST[3] > 0) { if (A3_count > 20) ANC_DIST[3] = kalman_filter(ANC_DIST[3], 3); else kalman_filter(ANC_DIST[3], 3); }
#if (MAX_ANCHOR_LIST_SIZE == 8)
                    if (ANC_DIST[4] > 0) { if (A4_count > 20) ANC_DIST[4] = kalman_filter(ANC_DIST[4], 4); else kalman_filter(ANC_DIST[4], 4); }
                    if (ANC_DIST[5] > 0) { if (A5_count > 20) ANC_DIST[5] = kalman_filter(ANC_DIST[5], 5); else kalman_filter(ANC_DIST[5], 5); }
                    if (ANC_DIST[6] > 0) { if (A6_count > 20) ANC_DIST[6] = kalman_filter(ANC_DIST[6], 6); else kalman_filter(ANC_DIST[6], 6); }
                    if (ANC_DIST[7] > 0) { if (A7_count > 20) ANC_DIST[7] = kalman_filter(ANC_DIST[7], 7); else kalman_filter(ANC_DIST[7], 7); }
#endif
                }

                int result = 0;
                vec3d anchorArray[4];
                vec3d report = {0};

                if ((instance_mode == TAG) && (!((MAX_TAG_110K == 1) || (MAX_TAG_68M == 1))))
                {
                    int Range_deca[4];
                    anchorArray[0].x = 0; anchorArray[0].y = 0; anchorArray[0].z = 0;
                    anchorArray[1].x = 2; anchorArray[1].y = 0; anchorArray[1].z = 0;
                    anchorArray[2].x = 2; anchorArray[2].y = 2; anchorArray[2].z = 0;
                    anchorArray[3].x = 0; anchorArray[3].y = 2; anchorArray[3].z = 0;

                    if (valid >= 0x07)
                    {
                        Range_deca[0] = ANC_DIST[0];
                        Range_deca[1] = ANC_DIST[1];
                        Range_deca[2] = ANC_DIST[2];
                        Range_deca[3] = ANC_DIST[3];

                        if (valid == 0x0f)
                            result = GetLocation(&report, 1, &anchorArray[0], &Range_deca[0]);
                        else
                            result = GetLocation(&report, 0, &anchorArray[0], &Range_deca[0]);
                    }
                }

#if (MAX_ANCHOR_LIST_SIZE == 4)
                /*
                 * ===== CAN 总线输出 =====
                 * 只有标签端才发送 CAN 数据（基站不需要）
                 * 发送两帧 CAN 数据：
                 *   帧 1 (ID=0x100)：4 个基站的距离值（各 2 字节 int16，单位 mm）
                 *   帧 2 (ID=0x101)：标签坐标 + 解算状态
                 */
                if ((instance_mode == TAG) && (!((MAX_TAG_110K == 1) || (MAX_TAG_68M == 1))))
                {
                    uint8_t can_buf[8];
                    /* Frame 1 (ID=0x100)：4 个基站的距离值 */
                    can_buf[0] = (ANC_DIST[0] >> 8) & 0xFF;
                    can_buf[1] = ANC_DIST[0] & 0xFF;
                    can_buf[2] = (ANC_DIST[1] >> 8) & 0xFF;
                    can_buf[3] = ANC_DIST[1] & 0xFF;
                    can_buf[4] = (ANC_DIST[2] >> 8) & 0xFF;
                    can_buf[5] = ANC_DIST[2] & 0xFF;
                    can_buf[6] = (ANC_DIST[3] >> 8) & 0xFF;
                    can_buf[7] = ANC_DIST[3] & 0xFF;
                    CAN1_SendData(CAN_ID_UWB_DIST, can_buf, 8);

                    /* Frame 2 (ID=0x101)：标签坐标 + 解算状态 */
                    can_buf[0] = taddr;
                    can_buf[1] = valid;
                    int16_t loc_x = 0;
                    int16_t loc_y = 0;
                    uint8_t solve_ok = (result > 0) ? 1 : 0;
                    if (solve_ok)
                    {
                        loc_x = (int16_t)(report.x * 100);
                        loc_y = (int16_t)(report.y * 100);
                    }
                    can_buf[2] = (loc_x >> 8) & 0xFF;
                    can_buf[3] = loc_x & 0xFF;
                    can_buf[4] = (loc_y >> 8) & 0xFF;
                    can_buf[5] = loc_y & 0xFF;
                    can_buf[6] = solve_ok;
                    can_buf[7] = g_uwb_can_seq++;
                    CAN1_SendData(CAN_ID_UWB_LOC, can_buf, 8);
                }
#endif

                instance_cleardisttableall();
            }
        }
    }
}

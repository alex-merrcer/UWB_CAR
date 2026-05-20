#include "sensor_data.h"

#include "adc.h"
#include "gy95.h"

/*
 * ============================================================================
 * 文件名：sensor_data.c
 * ============================================================================
 * 【文件功能】传感器数据聚合与缓存
 * 【在系统中的角色】
 *   该模块负责把“直接面向硬件的传感器驱动”整理成控制链更容易消费的统一快照。
 *   当前主要管理两类数据：
 *   1. GY95 输出的航向角；
 *   2. ADC 采集的模拟量数值。
 *
 * 【为什么要单独做这一层】
 *   - 上层控制逻辑不需要知道 GY95/ADC 的底层访问细节；
 *   - 各类传感器刷新节奏不同，聚合后便于统一管理；
 *   - 协作式调度下，需要明确哪些采样动作允许跨多个周期分摊。
 *
 * 【本次工程化优化点】
 *   之前如果直接一次性做多次 ADC 平均采样，会拉长当前 phase 的执行时间。
 *   现在改成“每个周期只采 1 次，累计多次后再更新均值”，这样更符合协作式调度。
 * ============================================================================
 */

#define SENSOR_ADC_PERIOD_MS 50U /* ADC 采样周期：每 50ms 采一次 */
#define SENSOR_ADC_AVG_COUNT 8U  /* 连续累计 8 次后更新一次平均值 */

static SensorData_t g_sensor_data;   /* 当前对外提供的传感器快照 */
static uint32_t g_last_adc_ms = 0U;  /* 上一次 ADC 采样时间 */
static uint32_t g_adc_accumulator = 0U; /* ADC 累积和，用于均值滤波 */
static uint8_t g_adc_sample_count = 0U; /* 当前已经累计了多少次 ADC 样本 */

/*
 * 【函数】sensor_data_init
 * 【功能】初始化统一传感器缓存
 * 【说明】
 *   这里只初始化软件缓存，不负责底层硬件外设上电配置。
 *   ADC/GY95 的硬件初始化已经在 app_init() 阶段完成。
 */
void sensor_data_init(void)
{
    g_sensor_data.gas_adc_value = 0U;
    g_sensor_data.yaw_deg = 0.0f;
    g_sensor_data.raw_yaw_deg = 0.0f;
    g_sensor_data.yaw_valid = 0U;
    g_sensor_data.update_time_ms = 0U;

    g_last_adc_ms = 0U;
    g_adc_accumulator = 0U;
    g_adc_sample_count = 0U;
}

/*
 * 【函数】sensor_process
 * 【功能】周期刷新传感器数据
 * 【参数】now_ms：当前系统毫秒时间
 * 【处理内容】
 *   1. 刷新 GY95 航向数据；
 *   2. 按较低频率做一次 ADC 采样；
 *   3. 将多个 ADC 样本跨周期累积后再更新平均值。
 */
void sensor_process(uint32_t now_ms)
{
    Gy95Data_t gy95_data;

    /* GY95 自己内部已经做了轮询限频，这里每轮都调用即可。 */
    gy95_poll(now_ms);
    if (gy95_get_data(&gy95_data))
    {
        g_sensor_data.yaw_deg = gy95_data.relative_yaw_deg;
        g_sensor_data.raw_yaw_deg = gy95_data.raw_yaw_deg;
        g_sensor_data.yaw_valid = gy95_data.ready && !gy95_data.fault;
        g_sensor_data.update_time_ms = now_ms;
    }
    else
    {
        /* 如果这一轮没有取到有效 IMU 数据，则明确把有效标志拉低。 */
        g_sensor_data.yaw_valid = 0U;
    }

    /*
     * ADC 采用低频、分摊式采样：
     * - 避免在当前 phase 内连续阻塞做很多次 ADC 转换；
     * - 通过跨多个调度周期累计样本，仍然能获得一定的均值滤波效果。
     */
    if ((g_last_adc_ms == 0U) || ((now_ms - g_last_adc_ms) >= SENSOR_ADC_PERIOD_MS))
    {
        g_adc_accumulator += Get_Adc(1);
        g_adc_sample_count++;

        if (g_adc_sample_count >= SENSOR_ADC_AVG_COUNT)
        {
            g_sensor_data.gas_adc_value =
                (uint16_t)(g_adc_accumulator / g_adc_sample_count);
            g_adc_accumulator = 0U;
            g_adc_sample_count = 0U;
        }

        g_last_adc_ms = now_ms;
    }
}

/*
 * 【函数】sensor_data_get
 * 【功能】获取当前传感器快照
 * 【返回值】指向只读缓存的指针
 */
const SensorData_t *sensor_data_get(void)
{
    return &g_sensor_data;
}

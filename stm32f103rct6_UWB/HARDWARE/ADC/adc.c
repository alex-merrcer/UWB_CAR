/*
 * ============================================================================
 * 文件名：adc.c
 * ============================================================================
 * 【文件功能】ADC1 模拟量采样模块实现
 * 【在系统中的角色】
 *   封装 STM32F103 的 ADC1 外设，提供单次采样和多次平均采样接口。
 *   调用链：sensor_data.c → Get_Adc_Average() → ADC1 → PA1 引脚
 * 【核心内容】
 *   1. Adc_Init()        — 初始化 ADC1，PA1 配置为模拟输入
 *   2. Get_Adc()         — 单次软件触发采样，返回 12 位原始值
 *   3. Get_Adc_Average() — 多次采样求平均，抑制模拟量噪声
 * 【ADC 时钟】
 *   APB2 = 72MHz，分频 6 → ADC 时钟 = 12MHz（规格要求 ≤ 14MHz）
 *   采样时间 = 239.5 个周期 → 单次转换 ≈ 20μs
 * ============================================================================
 */
#include "adc.h"
#include "delay.h"

/*
 * 【函数】Adc_Init
 * 【功能】初始化 ADC1 和 PA1 引脚
 * 【配置】
 *   - PA1 = 模拟输入模式
 *   - ADC1 = 独立模式、单通道、单次转换、软件触发
 *   - 数据右对齐（12 位有效，高 20 位为 0）
 * 【调用时机】系统启动时调用一次
 */
void Adc_Init(void)
{
    ADC_InitTypeDef adc_init_structure;
    GPIO_InitTypeDef gpio_init_structure;

    /* 打开 GPIOA 和 ADC1 外设时钟 */
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_ADC1, ENABLE);

    /* ADC 时钟 = PCLK2 / 6 = 72MHz / 6 = 12MHz（必须 ≤ 14MHz） */
    RCC_ADCCLKConfig(RCC_PCLK2_Div6);

    /* PA1 配置为模拟输入（GPIO_Mode_AIN 禁用数字输入缓冲） */
    gpio_init_structure.GPIO_Pin = GPIO_Pin_1;
    gpio_init_structure.GPIO_Mode = GPIO_Mode_AIN;
    GPIO_Init(GPIOA, &gpio_init_structure);

    /* 先复位 ADC1，清空可能残留的配置 */
    ADC_DeInit(ADC1);

    /* 配置 ADC1 为独立、单通道、单次转换模式 */
    adc_init_structure.ADC_Mode = ADC_Mode_Independent;          /* 独立模式（非双 ADC） */
    adc_init_structure.ADC_ScanConvMode = DISABLE;               /* 关闭扫描（只转换单通道） */
    adc_init_structure.ADC_ContinuousConvMode = DISABLE;         /* 单次转换（非连续） */
    adc_init_structure.ADC_ExternalTrigConv = ADC_ExternalTrigConv_None; /* 软件触发 */
    adc_init_structure.ADC_DataAlign = ADC_DataAlign_Right;      /* 右对齐 */
    adc_init_structure.ADC_NbrOfChannel = 1;                     /* 转换 1 个通道 */
    ADC_Init(ADC1, &adc_init_structure);

    /* 使能 ADC1 */
    ADC_Cmd(ADC1, ENABLE);

    /* 复位校准：清除校准寄存器中的旧值 */
    ADC_ResetCalibration(ADC1);
    while (ADC_GetResetCalibrationStatus(ADC1))   /* 等待复位校准完成 */
    {
    }

    /* 启动校准：ADC 内部自动测量偏移误差 */
    ADC_StartCalibration(ADC1);
    while (ADC_GetCalibrationStatus(ADC1))        /* 等待校准完成 */
    {
    }
}

/*
 * 【函数】Get_Adc
 * 【功能】读取一次指定 ADC 通道的原始采样值
 * 【参数】ch — ADC 通道号（如 1 = PA1, 2 = PA2, ...）
 * 【返回】12 位原始转换结果（0~4095）
 * 【注意】采样时间设为 239.5 周期，牺牲速度换取稳定性
 */
u16 Get_Adc(u8 ch)
{
    /* 指定采样通道，采样时间 = 239.5 周期（最长，最稳定） */
    ADC_RegularChannelConfig(ADC1, ch, 1, ADC_SampleTime_239Cycles5);

    /* 软件触发一次转换 */
    ADC_SoftwareStartConvCmd(ADC1, ENABLE);

    /* 等待转换完成（EOC 标志置位） */
    while (!ADC_GetFlagStatus(ADC1, ADC_FLAG_EOC))
    {
    }

    /* 读取转换结果（12 位，0~4095） */
    return ADC_GetConversionValue(ADC1);
}

/*
 * 【函数】Get_Adc_Average
 * 【功能】对指定通道进行多次采样并求平均值
 * 【参数】ch — ADC 通道号，times — 采样次数
 * 【返回】平均后的采样值
 * 【用途】单次采样可能有噪声，多次平均可有效抑制随机抖动
 * 【注意】每次采样间隔 5ms，总耗时 = times × 5ms
 */
u16 Get_Adc_Average(u8 ch, u8 times)
{
    u32 temp_val = 0;
    u8 sample_index;

    /* 连续采样 times 次并累加 */
    for (sample_index = 0; sample_index < times; sample_index++)
    {
        temp_val += Get_Adc(ch);
        delay_ms(5);    /* 间隔 5ms，让 ADC 内部电容放电 */
    }

    /* 求平均值并返回 */
    return (u16)(temp_val / times);
}

/*
 * ============================================================================
 * 文件名：encoder_feedback.c
 * ============================================================================
 * 【文件功能】编码器采集与轮速估计实现
 * 【在系统中的角色】
 *   使用 TIM3/TIM4 的正交编码器模式采集左右轮脉冲，
 *   将脉冲增量转换为线速度(m/s)和等效步频(步/s)，
 *   缓存在全局结构体中供步进闭环、遥测和安全保护模块使用。
 * 【硬件配置】
 *   左轮编码器 → TIM3（PA6=A相, PA7=B相），正交模式
 *   右轮编码器 → TIM4（PB6=A相, PB7=B相），正交模式
 *   计数模式：TI12（A、B 相都计数，4 倍频）
 * 【速度计算公式】
 *   转速 = delta / encoder_counts_per_rev（圈/采样周期）
 *   线速度 = 转速 × 轮周长 / dt
 *   步频 = 转速 × (steps_per_rev × microsteps) / dt
 * 【调用链】
 *   main loop → encoder_feedback_process() → 读取 TIM 计数 → 计算速度
 *   stepper.c → encoder_feedback_get() → 获取步频用于 PI 闭环
 *   pose_estimator.c → encoder_feedback_get() → 获取速度用于里程计
 * ============================================================================
 */
#include "encoder_feedback.h"
#include "app_config.h"
#include "drive_hw.h"

/*
 * 【结构体】EncoderAxisHw_t — 单轴编码器硬件配置
 * 【说明】存储编码器的定时器和引脚信息，用于初始化
 */
typedef struct
{
    TIM_TypeDef *timer;     /* 定时器实例（TIM3 或 TIM4） */
    GPIO_TypeDef *port;     /* GPIO 端口 */
    uint16_t pin_a;         /* A 相引脚 */
    uint16_t pin_b;         /* B 相引脚 */
} EncoderAxisHw_t;

/* 全局编码器反馈数据 */
static EncoderFeedback_t g_encoder_feedback;

/* 左轮编码器硬件配置（TIM3, PA6/PA7） */
static const EncoderAxisHw_t g_left_encoder_hw = {
    DRIVE_LEFT_ENCODER_TIMER,
    DRIVE_LEFT_ENCODER_PORT,
    DRIVE_LEFT_ENCODER_PIN_A,
    DRIVE_LEFT_ENCODER_PIN_B,
};

/* 右轮编码器硬件配置（TIM4, PB6/PB7） */
static const EncoderAxisHw_t g_right_encoder_hw = {
    DRIVE_RIGHT_ENCODER_TIMER,
    DRIVE_RIGHT_ENCODER_PORT,
    DRIVE_RIGHT_ENCODER_PIN_A,
    DRIVE_RIGHT_ENCODER_PIN_B,
};

/*
 * 【函数】encoder_feedback_steps_per_rev
 * 【功能】计算每圈对应的步进步数（含细分）
 * 【公式】steps_per_rev × microsteps，例如 200 × 16 = 3200
 */
static float encoder_feedback_steps_per_rev(void)
{
    const AppConfig_t *config = app_config_get();
    return config->steps_per_rev * config->microsteps;
}

/*
 * 【函数】encoder_feedback_axis_gpio_init
 * 【功能】初始化单轴编码器的 GPIO 引脚
 * 【配置】上拉输入（GPIO_Mode_IPU），编码器默认高电平
 */
static void encoder_feedback_axis_gpio_init(const EncoderAxisHw_t *axis_hw)
{
    GPIO_InitTypeDef gpio_init_structure;

    gpio_init_structure.GPIO_Pin = axis_hw->pin_a | axis_hw->pin_b;
    gpio_init_structure.GPIO_Mode = GPIO_Mode_IPU;   /* 上拉输入 */
    gpio_init_structure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(axis_hw->port, &gpio_init_structure);
}

/*
 * 【函数】encoder_feedback_axis_timer_init
 * 【功能】初始化单轴编码器的定时器为正交编码器模式
 * 【配置】
 *   - 预分频 = 0（不分频）
 *   - 周期 = 0xFFFF（16 位计数器）
 *   - 编码器模式 = TI12（A、B 相都计数，4 倍频）
 *   - 初始计数 = 0
 */
static void encoder_feedback_axis_timer_init(const EncoderAxisHw_t *axis_hw)
{
    TIM_TimeBaseInitTypeDef tim_base_init_structure;

    TIM_DeInit(axis_hw->timer);   /* 复位定时器 */
    TIM_TimeBaseStructInit(&tim_base_init_structure);
    tim_base_init_structure.TIM_Prescaler = 0U;         /* 不分频 */
    tim_base_init_structure.TIM_Period = 0xFFFFU;       /* 16 位最大值 */
    tim_base_init_structure.TIM_CounterMode = TIM_CounterMode_Up;
    tim_base_init_structure.TIM_ClockDivision = TIM_CKD_DIV1;
    TIM_TimeBaseInit(axis_hw->timer, &tim_base_init_structure);

    /* 配置正交编码器接口：TI12 模式，双沿计数（4 倍频） */
    TIM_EncoderInterfaceConfig(
        axis_hw->timer,
        TIM_EncoderMode_TI12,
        TIM_ICPolarity_Rising,
        TIM_ICPolarity_Rising);
    TIM_SetCounter(axis_hw->timer, 0U);   /* 清零计数器 */
    TIM_Cmd(axis_hw->timer, ENABLE);      /* 启动定时器 */
}

/*
 * 【函数】encoder_feedback_init
 * 【功能】初始化编码器反馈模块
 * 【执行流程】
 *   1. 使能 GPIOA/GPIOB/AFIO 和 TIM3/TIM4 时钟
 *   2. 初始化左右轮编码器 GPIO
 *   3. 初始化左右轮编码器定时器
 *   4. 清零所有反馈数据
 */
void encoder_feedback_init(void)
{
    /* 使能时钟 */
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_GPIOB | RCC_APB2Periph_AFIO, ENABLE);
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM3 | RCC_APB1Periph_TIM4, ENABLE);

    /* 初始化左右轮编码器硬件 */
    encoder_feedback_axis_gpio_init(&g_left_encoder_hw);
    encoder_feedback_axis_gpio_init(&g_right_encoder_hw);
    encoder_feedback_axis_timer_init(&g_left_encoder_hw);
    encoder_feedback_axis_timer_init(&g_right_encoder_hw);

    /* 清零反馈数据 */
    g_encoder_feedback.left_count = 0;
    g_encoder_feedback.right_count = 0;
    g_encoder_feedback.left_delta = 0;
    g_encoder_feedback.right_delta = 0;
    g_encoder_feedback.left_speed_mps = 0.0f;
    g_encoder_feedback.right_speed_mps = 0.0f;
    g_encoder_feedback.left_steps_per_s = 0.0f;
    g_encoder_feedback.right_steps_per_s = 0.0f;
    g_encoder_feedback.ready = 0U;
    g_encoder_feedback.update_time_ms = 0U;
}

/*
 * 【函数】encoder_feedback_process
 * 【功能】周期性编码器采样与速度计算（主循环调用）
 * 【参数】now_ms — 当前系统时间（毫秒）
 * 【执行逻辑】
 *   1. 按 encoder_sample_period_ms 控制采样频率
 *   2. 读取 TIM3/TIM4 计数器值（即本周期脉冲增量）
 *   3. 清零硬件计数器，准备下一次采样
 *   4. 根据配置反转编码器方向
 *   5. 计算线速度和等效步频
 *   6. 更新全局反馈数据
 * 【速度计算】
 *   线速度 = (delta / counts_per_rev) × 轮周长 / dt
 *   步频 = (delta / counts_per_rev) × (steps_per_rev × microsteps) / dt
 */
void encoder_feedback_process(uint32_t now_ms)
{
    const AppConfig_t *config = app_config_get();
    float dt_s;
    float rev_per_count;
    float wheel_circumference_m;
    float steps_per_rev;
    int16_t left_delta;
    int16_t right_delta;

    /* 按采样周期控制调用频率 */
    if ((g_encoder_feedback.update_time_ms != 0U) &&
        ((now_ms - g_encoder_feedback.update_time_ms) < config->encoder_sample_period_ms))
    {
        return;
    }

    /* 计算实际控制周期（秒） */
    dt_s = (g_encoder_feedback.update_time_ms == 0U)
               ? (((float)config->encoder_sample_period_ms) / 1000.0f)
               : ((float)(now_ms - g_encoder_feedback.update_time_ms) / 1000.0f);
    if (dt_s <= 0.0f)
    {
        dt_s = ((float)config->encoder_sample_period_ms) / 1000.0f;
    }

    /* 读取硬件计数器值（本周期脉冲增量），然后清零 */
    left_delta = (int16_t)TIM_GetCounter(g_left_encoder_hw.timer);
    right_delta = (int16_t)TIM_GetCounter(g_right_encoder_hw.timer);
    TIM_SetCounter(g_left_encoder_hw.timer, 0U);
    TIM_SetCounter(g_right_encoder_hw.timer, 0U);

    /* 根据配置反转编码器方向 */
    if (config->left_encoder_reverse)
    {
        left_delta = (int16_t)(-left_delta);
    }
    if (config->right_encoder_reverse)
    {
        right_delta = (int16_t)(-right_delta);
    }

    /* 预计算换算系数 */
    rev_per_count = 1.0f / (float)config->encoder_counts_per_rev;   /* 每脉冲对应圈数 */
    wheel_circumference_m = 2.0f * 3.1415926f * config->wheel_radius_m;   /* 轮周长 */
    steps_per_rev = encoder_feedback_steps_per_rev();   /* 每圈步数（含细分） */

    /* 更新累计计数和本周期增量 */
    g_encoder_feedback.left_delta = left_delta;
    g_encoder_feedback.right_delta = right_delta;
    g_encoder_feedback.left_count += left_delta;
    g_encoder_feedback.right_count += right_delta;

    /* 计算线速度：(脉冲 × 每脉冲圈数 × 轮周长) / 时间 */
    g_encoder_feedback.left_speed_mps =
        (((float)left_delta) * rev_per_count * wheel_circumference_m) / dt_s;
    g_encoder_feedback.right_speed_mps =
        (((float)right_delta) * rev_per_count * wheel_circumference_m) / dt_s;

    /* 计算等效步频：(脉冲 × 每脉冲圈数 × 每圈步数) / 时间 */
    g_encoder_feedback.left_steps_per_s =
        (((float)left_delta) * rev_per_count * steps_per_rev) / dt_s;
    g_encoder_feedback.right_steps_per_s =
        (((float)right_delta) * rev_per_count * steps_per_rev) / dt_s;

    g_encoder_feedback.ready = 1U;          /* 标记数据就绪 */
    g_encoder_feedback.update_time_ms = now_ms;
}

/*
 * 【函数】encoder_feedback_reset_counts
 * 【功能】重置编码器计数器和反馈数据
 * 【使用场景】导航任务开始时、停车后调用
 */
void encoder_feedback_reset_counts(void)
{
    TIM_SetCounter(g_left_encoder_hw.timer, 0U);
    TIM_SetCounter(g_right_encoder_hw.timer, 0U);
    g_encoder_feedback.left_count = 0;
    g_encoder_feedback.right_count = 0;
    g_encoder_feedback.left_delta = 0;
    g_encoder_feedback.right_delta = 0;
    g_encoder_feedback.left_speed_mps = 0.0f;
    g_encoder_feedback.right_speed_mps = 0.0f;
    g_encoder_feedback.left_steps_per_s = 0.0f;
    g_encoder_feedback.right_steps_per_s = 0.0f;
}

/*
 * 【函数】encoder_feedback_get
 * 【功能】获取编码器反馈数据的只读指针
 * 【返回】指向全局 EncoderFeedback_t 的常量指针
 */
const EncoderFeedback_t *encoder_feedback_get(void)
{
    return &g_encoder_feedback;
}

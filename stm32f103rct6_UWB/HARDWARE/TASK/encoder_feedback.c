#include "encoder_feedback.h"

#include "app_config.h"

typedef struct
{
    TIM_TypeDef *tim;
    GPIO_TypeDef *port_a;
    GPIO_TypeDef *port_b;
    uint16_t pin_a;
    uint16_t pin_b;
    int8_t reverse;
} EncoderAxisHw_t;

static EncoderFeedback_t g_encoder_feedback;

static const EncoderAxisHw_t g_left_encoder_hw =
{
    TIM3, GPIOA, GPIOA, GPIO_Pin_6, GPIO_Pin_7, 0
};

static const EncoderAxisHw_t g_right_encoder_hw =
{
    TIM4, GPIOB, GPIOB, GPIO_Pin_6, GPIO_Pin_7, 0
};

static float encoder_feedback_steps_per_rev(void)
{
    const AppConfig_t *config = app_config_get();
    return config->steps_per_rev * config->microsteps;
}

static void encoder_feedback_axis_gpio_init(const EncoderAxisHw_t *axis_hw)
{
    GPIO_InitTypeDef gpio_init_structure;

    gpio_init_structure.GPIO_Pin = axis_hw->pin_a | axis_hw->pin_b;
    gpio_init_structure.GPIO_Mode = GPIO_Mode_IPU;
    gpio_init_structure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(axis_hw->port_a, &gpio_init_structure);
}

static void encoder_feedback_axis_timer_init(const EncoderAxisHw_t *axis_hw)
{
    TIM_TimeBaseInitTypeDef tim_base_init_structure;

    TIM_DeInit(axis_hw->tim);
    TIM_TimeBaseStructInit(&tim_base_init_structure);
    tim_base_init_structure.TIM_Prescaler = 0U;
    tim_base_init_structure.TIM_Period = 0xFFFFU;
    tim_base_init_structure.TIM_CounterMode = TIM_CounterMode_Up;
    tim_base_init_structure.TIM_ClockDivision = TIM_CKD_DIV1;
    TIM_TimeBaseInit(axis_hw->tim, &tim_base_init_structure);
    TIM_EncoderInterfaceConfig(axis_hw->tim, TIM_EncoderMode_TI12, TIM_ICPolarity_Rising, TIM_ICPolarity_Rising);
    TIM_SetCounter(axis_hw->tim, 0U);
    TIM_Cmd(axis_hw->tim, ENABLE);
}

void encoder_feedback_init(void)
{
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_GPIOB | RCC_APB2Periph_AFIO, ENABLE);
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM3 | RCC_APB1Periph_TIM4, ENABLE);

    encoder_feedback_axis_gpio_init(&g_left_encoder_hw);
    encoder_feedback_axis_gpio_init(&g_right_encoder_hw);
    encoder_feedback_axis_timer_init(&g_left_encoder_hw);
    encoder_feedback_axis_timer_init(&g_right_encoder_hw);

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

void encoder_feedback_process(uint32_t now_ms)
{
    const AppConfig_t *config = app_config_get();
    float dt_s;
    float rev_per_count;
    float wheel_circumference_m;
    float steps_per_rev;
    int16_t left_delta;
    int16_t right_delta;

    if ((g_encoder_feedback.update_time_ms != 0U) &&
        ((now_ms - g_encoder_feedback.update_time_ms) < config->encoder_sample_period_ms))
    {
        return;
    }

    dt_s = (g_encoder_feedback.update_time_ms == 0U) ?
           (((float)config->encoder_sample_period_ms) / 1000.0f) :
           ((float)(now_ms - g_encoder_feedback.update_time_ms) / 1000.0f);
    if (dt_s <= 0.0f)
    {
        dt_s = ((float)config->encoder_sample_period_ms) / 1000.0f;
    }

    left_delta = (int16_t)TIM_GetCounter(g_left_encoder_hw.tim);
    right_delta = (int16_t)TIM_GetCounter(g_right_encoder_hw.tim);
    TIM_SetCounter(g_left_encoder_hw.tim, 0U);
    TIM_SetCounter(g_right_encoder_hw.tim, 0U);

    if (config->left_encoder_reverse)
    {
        left_delta = (int16_t)(-left_delta);
    }

    if (config->right_encoder_reverse)
    {
        right_delta = (int16_t)(-right_delta);
    }

    rev_per_count = 1.0f / (float)config->encoder_counts_per_rev;
    wheel_circumference_m = 2.0f * 3.1415926f * config->wheel_radius_m;
    steps_per_rev = encoder_feedback_steps_per_rev();

    g_encoder_feedback.left_delta = left_delta;
    g_encoder_feedback.right_delta = right_delta;
    g_encoder_feedback.left_count += left_delta;
    g_encoder_feedback.right_count += right_delta;

    g_encoder_feedback.left_speed_mps = (((float)left_delta) * rev_per_count * wheel_circumference_m) / dt_s;
    g_encoder_feedback.right_speed_mps = (((float)right_delta) * rev_per_count * wheel_circumference_m) / dt_s;
    g_encoder_feedback.left_steps_per_s = (((float)left_delta) * rev_per_count * steps_per_rev) / dt_s;
    g_encoder_feedback.right_steps_per_s = (((float)right_delta) * rev_per_count * steps_per_rev) / dt_s;
    g_encoder_feedback.ready = 1U;
    g_encoder_feedback.update_time_ms = now_ms;
}

void encoder_feedback_reset_counts(void)
{
    TIM_SetCounter(g_left_encoder_hw.tim, 0U);
    TIM_SetCounter(g_right_encoder_hw.tim, 0U);
    g_encoder_feedback.left_count = 0;
    g_encoder_feedback.right_count = 0;
    g_encoder_feedback.left_delta = 0;
    g_encoder_feedback.right_delta = 0;
    g_encoder_feedback.left_speed_mps = 0.0f;
    g_encoder_feedback.right_speed_mps = 0.0f;
    g_encoder_feedback.left_steps_per_s = 0.0f;
    g_encoder_feedback.right_steps_per_s = 0.0f;
}

const EncoderFeedback_t *encoder_feedback_get(void)
{
    return &g_encoder_feedback;
}

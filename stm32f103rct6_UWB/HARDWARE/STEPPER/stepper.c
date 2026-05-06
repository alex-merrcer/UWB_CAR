#include "stepper.h"

#include "app_config.h"

#define STEPPER_TIM_HZ               10000.0f
#define STEPPER_TIM_PSC              71U
#define STEPPER_TIM_ARR              99U
#define STEPPER_PI_F                 3.1415926f

typedef struct
{
    float kp;
    float ki;
    float integral;
    float integral_limit;
} StepperWheelPi_t;

typedef struct
{
    GPIO_TypeDef *step_port;
    uint16_t step_pin;
    GPIO_TypeDef *dir_port;
    uint16_t dir_pin;
    int32_t position_steps;
    float target_steps_per_s;
    float current_steps_per_s;
    float phase_accumulator;
    uint8_t step_high_pending;
    uint8_t dir_inverted;
    StepperWheelPi_t wheel_pi;
} StepperAxis_t;

static StepperAxis_t g_left_axis;
static StepperAxis_t g_right_axis;
static uint8_t g_driver_enabled = 0U;
static StepperStatus_t g_stepper_status;

static float stepper_absf(float value)
{
    return (value < 0.0f) ? -value : value;
}

static float stepper_clampf(float value, float min_value, float max_value)
{
    if (value < min_value)
    {
        return min_value;
    }
    if (value > max_value)
    {
        return max_value;
    }
    return value;
}

static float stepper_steps_per_meter(void)
{
    const AppConfig_t *config = app_config_get();
    return (config->steps_per_rev * config->microsteps) / (2.0f * STEPPER_PI_F * config->wheel_radius_m);
}

static void stepper_pi_reset(StepperAxis_t *axis)
{
    axis->wheel_pi.integral = 0.0f;
}

static float stepper_pi_apply(StepperAxis_t *axis, float target_steps_per_s, float measured_steps_per_s, float dt_s)
{
    float error = target_steps_per_s - measured_steps_per_s;
    float correction;

    axis->wheel_pi.integral += error * axis->wheel_pi.ki * dt_s;
    if (axis->wheel_pi.integral > axis->wheel_pi.integral_limit)
    {
        axis->wheel_pi.integral = axis->wheel_pi.integral_limit;
    }
    if (axis->wheel_pi.integral < -axis->wheel_pi.integral_limit)
    {
        axis->wheel_pi.integral = -axis->wheel_pi.integral_limit;
    }

    correction = (axis->wheel_pi.kp * error) + axis->wheel_pi.integral;
    return target_steps_per_s + correction;
}

static void stepper_set_direction(const StepperAxis_t *axis, uint8_t forward)
{
    uint8_t output_high = forward ^ axis->dir_inverted;

    if (output_high)
    {
        GPIO_SetBits(axis->dir_port, axis->dir_pin);
    }
    else
    {
        GPIO_ResetBits(axis->dir_port, axis->dir_pin);
    }
}

static void stepper_timer_init(void)
{
    TIM_TimeBaseInitTypeDef tim_base_init_structure;
    NVIC_InitTypeDef nvic_init_structure;

    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM2, ENABLE);

    TIM_TimeBaseStructInit(&tim_base_init_structure);
    tim_base_init_structure.TIM_Prescaler = STEPPER_TIM_PSC;
    tim_base_init_structure.TIM_Period = STEPPER_TIM_ARR;
    tim_base_init_structure.TIM_CounterMode = TIM_CounterMode_Up;
    tim_base_init_structure.TIM_ClockDivision = TIM_CKD_DIV1;
    TIM_TimeBaseInit(TIM2, &tim_base_init_structure);

    TIM_ClearITPendingBit(TIM2, TIM_IT_Update);
    TIM_ITConfig(TIM2, TIM_IT_Update, ENABLE);

    nvic_init_structure.NVIC_IRQChannel = TIM2_IRQn;
    nvic_init_structure.NVIC_IRQChannelPreemptionPriority = 1U;
    nvic_init_structure.NVIC_IRQChannelSubPriority = 0U;
    nvic_init_structure.NVIC_IRQChannelCmd = ENABLE;
    NVIC_Init(&nvic_init_structure);

    TIM_Cmd(TIM2, ENABLE);
}

static void stepper_gpio_init(void)
{
    GPIO_InitTypeDef gpio_init_structure;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOC, ENABLE);

    gpio_init_structure.GPIO_Pin = GPIO_Pin_0 | GPIO_Pin_1 | GPIO_Pin_2 | GPIO_Pin_3 | GPIO_Pin_4;
    gpio_init_structure.GPIO_Speed = GPIO_Speed_50MHz;
    gpio_init_structure.GPIO_Mode = GPIO_Mode_Out_PP;
    GPIO_Init(GPIOC, &gpio_init_structure);

    GPIO_ResetBits(GPIOC, GPIO_Pin_0 | GPIO_Pin_1 | GPIO_Pin_2 | GPIO_Pin_3);
    GPIO_SetBits(GPIOC, GPIO_Pin_4);
}

static void stepper_axis_tick(StepperAxis_t *axis)
{
    const AppConfig_t *config = app_config_get();
    float ramp_delta = config->stepper_accel_steps_s2 / STEPPER_TIM_HZ;
    float speed_steps_per_s;
    uint8_t forward;

    if (axis->current_steps_per_s < axis->target_steps_per_s - ramp_delta)
    {
        axis->current_steps_per_s += ramp_delta;
    }
    else if (axis->current_steps_per_s > axis->target_steps_per_s + ramp_delta)
    {
        axis->current_steps_per_s -= ramp_delta;
    }
    else
    {
        axis->current_steps_per_s = axis->target_steps_per_s;
    }

    if (stepper_absf(axis->current_steps_per_s) < 1.0f)
    {
        axis->current_steps_per_s = 0.0f;
    }

    if (axis->current_steps_per_s == 0.0f)
    {
        axis->phase_accumulator = 0.0f;
        return;
    }

    forward = (axis->current_steps_per_s >= 0.0f) ? 1U : 0U;
    speed_steps_per_s = stepper_absf(axis->current_steps_per_s);
    stepper_set_direction(axis, forward);

    axis->phase_accumulator += speed_steps_per_s;
    if (axis->phase_accumulator >= STEPPER_TIM_HZ)
    {
        axis->phase_accumulator -= STEPPER_TIM_HZ;
        GPIO_SetBits(axis->step_port, axis->step_pin);
        axis->step_high_pending = 1U;
        axis->position_steps += forward ? 1 : -1;
    }
}

void stepper_init(void)
{
    stepper_gpio_init();

    g_left_axis.step_port = GPIOC;
    g_left_axis.step_pin = GPIO_Pin_0;
    g_left_axis.dir_port = GPIOC;
    g_left_axis.dir_pin = GPIO_Pin_1;
    g_left_axis.position_steps = 0;
    g_left_axis.target_steps_per_s = 0.0f;
    g_left_axis.current_steps_per_s = 0.0f;
    g_left_axis.phase_accumulator = 0.0f;
    g_left_axis.step_high_pending = 0U;
    g_left_axis.dir_inverted = (uint8_t)(app_config_get()->left_motor_reverse ? 1U : 0U);
    g_left_axis.wheel_pi.kp = app_config_get()->wheel_speed_kp;
    g_left_axis.wheel_pi.ki = app_config_get()->wheel_speed_ki;
    g_left_axis.wheel_pi.integral = 0.0f;
    g_left_axis.wheel_pi.integral_limit = app_config_get()->wheel_speed_integral_limit;

    g_right_axis.step_port = GPIOC;
    g_right_axis.step_pin = GPIO_Pin_2;
    g_right_axis.dir_port = GPIOC;
    g_right_axis.dir_pin = GPIO_Pin_3;
    g_right_axis.position_steps = 0;
    g_right_axis.target_steps_per_s = 0.0f;
    g_right_axis.current_steps_per_s = 0.0f;
    g_right_axis.phase_accumulator = 0.0f;
    g_right_axis.step_high_pending = 0U;
    g_right_axis.dir_inverted = (uint8_t)(app_config_get()->right_motor_reverse ? 1U : 0U);
    g_right_axis.wheel_pi.kp = app_config_get()->wheel_speed_kp;
    g_right_axis.wheel_pi.ki = app_config_get()->wheel_speed_ki;
    g_right_axis.wheel_pi.integral = 0.0f;
    g_right_axis.wheel_pi.integral_limit = app_config_get()->wheel_speed_integral_limit;

    g_stepper_status.left_command_steps_per_s = 0.0f;
    g_stepper_status.right_command_steps_per_s = 0.0f;
    g_stepper_status.left_drive_steps_per_s = 0.0f;
    g_stepper_status.right_drive_steps_per_s = 0.0f;
    g_stepper_status.left_measured_steps_per_s = 0.0f;
    g_stepper_status.right_measured_steps_per_s = 0.0f;
    g_stepper_status.enabled = 0U;

    tmc2209_init();
    stepper_timer_init();
}

void stepper_enable(void)
{
    GPIO_ResetBits(GPIOC, GPIO_Pin_4);
    g_driver_enabled = 1U;
}

void stepper_disable(void)
{
    GPIO_SetBits(GPIOC, GPIO_Pin_4);
    g_driver_enabled = 0U;
}

void stepper_process(uint32_t now_ms, const EncoderFeedback_t *encoder_feedback)
{
    const AppConfig_t *config = app_config_get();
    static uint32_t last_control_ms = 0U;
    float dt_s;
    float left_measured = 0.0f;
    float right_measured = 0.0f;
    float left_drive;
    float right_drive;

    if ((last_control_ms != 0U) && ((now_ms - last_control_ms) < config->encoder_sample_period_ms))
    {
        return;
    }

    dt_s = (last_control_ms == 0U) ? (((float)config->encoder_sample_period_ms) / 1000.0f) :
           ((float)(now_ms - last_control_ms) / 1000.0f);
    if (dt_s <= 0.0f)
    {
        dt_s = ((float)config->encoder_sample_period_ms) / 1000.0f;
    }
    last_control_ms = now_ms;

    g_left_axis.wheel_pi.kp = config->wheel_speed_kp;
    g_left_axis.wheel_pi.ki = config->wheel_speed_ki;
    g_left_axis.wheel_pi.integral_limit = config->wheel_speed_integral_limit;
    g_right_axis.wheel_pi.kp = config->wheel_speed_kp;
    g_right_axis.wheel_pi.ki = config->wheel_speed_ki;
    g_right_axis.wheel_pi.integral_limit = config->wheel_speed_integral_limit;
    g_left_axis.dir_inverted = (uint8_t)(config->left_motor_reverse ? 1U : 0U);
    g_right_axis.dir_inverted = (uint8_t)(config->right_motor_reverse ? 1U : 0U);

    if ((encoder_feedback != 0) && encoder_feedback->ready)
    {
        left_measured = encoder_feedback->left_steps_per_s;
        right_measured = encoder_feedback->right_steps_per_s;
    }

    if ((g_stepper_status.left_command_steps_per_s == 0.0f) && (g_stepper_status.right_command_steps_per_s == 0.0f))
    {
        stepper_pi_reset(&g_left_axis);
        stepper_pi_reset(&g_right_axis);
        g_left_axis.target_steps_per_s = 0.0f;
        g_right_axis.target_steps_per_s = 0.0f;
    }

    if ((encoder_feedback != 0) && encoder_feedback->ready)
    {
        left_drive = stepper_pi_apply(&g_left_axis, g_stepper_status.left_command_steps_per_s, left_measured, dt_s);
        right_drive = stepper_pi_apply(&g_right_axis, g_stepper_status.right_command_steps_per_s, right_measured, dt_s);
    }
    else
    {
        left_drive = g_stepper_status.left_command_steps_per_s;
        right_drive = g_stepper_status.right_command_steps_per_s;
    }

    g_left_axis.target_steps_per_s = stepper_clampf(left_drive,
                                                    -config->max_wheel_linear_mps * stepper_steps_per_meter(),
                                                    config->max_wheel_linear_mps * stepper_steps_per_meter());
    g_right_axis.target_steps_per_s = stepper_clampf(right_drive,
                                                     -config->max_wheel_linear_mps * stepper_steps_per_meter(),
                                                     config->max_wheel_linear_mps * stepper_steps_per_meter());

    g_stepper_status.left_measured_steps_per_s = left_measured;
    g_stepper_status.right_measured_steps_per_s = right_measured;
    g_stepper_status.left_drive_steps_per_s = g_left_axis.target_steps_per_s;
    g_stepper_status.right_drive_steps_per_s = g_right_axis.target_steps_per_s;
    g_stepper_status.enabled = g_driver_enabled;
}

void stepper_apply_motion(const MotorSetpoint *command)
{
    float left_linear_mps;
    float right_linear_mps;
    float steps_per_meter = stepper_steps_per_meter();
    const AppConfig_t *config = app_config_get();
    float max_wheel_steps_s = config->max_wheel_linear_mps * steps_per_meter;

    if (command == 0)
    {
        stepper_stop();
        return;
    }

    if (!g_driver_enabled)
    {
        stepper_enable();
    }

    left_linear_mps = command->linear_mps - (command->angular_rps * (config->track_width_m * 0.5f));
    right_linear_mps = command->linear_mps + (command->angular_rps * (config->track_width_m * 0.5f));

    left_linear_mps = stepper_clampf(left_linear_mps, -config->max_wheel_linear_mps, config->max_wheel_linear_mps);
    right_linear_mps = stepper_clampf(right_linear_mps, -config->max_wheel_linear_mps, config->max_wheel_linear_mps);

    g_stepper_status.left_command_steps_per_s = stepper_clampf(left_linear_mps * steps_per_meter, -max_wheel_steps_s, max_wheel_steps_s);
    g_stepper_status.right_command_steps_per_s = stepper_clampf(right_linear_mps * steps_per_meter, -max_wheel_steps_s, max_wheel_steps_s);
    g_stepper_status.enabled = command->enabled;

}

void stepper_stop(void)
{
    g_stepper_status.left_command_steps_per_s = 0.0f;
    g_stepper_status.right_command_steps_per_s = 0.0f;
    g_left_axis.target_steps_per_s = 0.0f;
    g_right_axis.target_steps_per_s = 0.0f;
    stepper_pi_reset(&g_left_axis);
    stepper_pi_reset(&g_right_axis);
    g_stepper_status.enabled = 0U;
}

void stepper_emergency_stop(void)
{
    INTX_DISABLE();
    g_left_axis.target_steps_per_s = 0.0f;
    g_right_axis.target_steps_per_s = 0.0f;
    g_left_axis.current_steps_per_s = 0.0f;
    g_right_axis.current_steps_per_s = 0.0f;
    g_left_axis.phase_accumulator = 0.0f;
    g_right_axis.phase_accumulator = 0.0f;
    g_left_axis.step_high_pending = 0U;
    g_right_axis.step_high_pending = 0U;
    GPIO_ResetBits(GPIOC, GPIO_Pin_0 | GPIO_Pin_2);
    INTX_ENABLE();
    stepper_stop();
}

void differential_drive(float linear_vel, float angular_vel)
{
    MotorSetpoint command;

    command.linear_mps = linear_vel;
    command.angular_rps = angular_vel;
    command.left_steps_per_s = 0.0f;
    command.right_steps_per_s = 0.0f;
    command.enabled = ((stepper_absf(linear_vel) > 0.0001f) || (stepper_absf(angular_vel) > 0.0001f)) ? 1U : 0U;
    stepper_apply_motion(&command);
}

int32_t stepper_get_left_pos(void)
{
    return g_left_axis.position_steps;
}

int32_t stepper_get_right_pos(void)
{
    return g_right_axis.position_steps;
}

float stepper_get_left_steps_per_s(void)
{
    return g_left_axis.current_steps_per_s;
}

float stepper_get_right_steps_per_s(void)
{
    return g_right_axis.current_steps_per_s;
}

const StepperStatus_t *stepper_get_status(void)
{
    return &g_stepper_status;
}

void TIM2_IRQHandler(void)
{
    if (TIM_GetITStatus(TIM2, TIM_IT_Update) != RESET)
    {
        TIM_ClearITPendingBit(TIM2, TIM_IT_Update);

        if (g_left_axis.step_high_pending)
        {
            GPIO_ResetBits(g_left_axis.step_port, g_left_axis.step_pin);
            g_left_axis.step_high_pending = 0U;
        }

        if (g_right_axis.step_high_pending)
        {
            GPIO_ResetBits(g_right_axis.step_port, g_right_axis.step_pin);
            g_right_axis.step_high_pending = 0U;
        }

        if (g_driver_enabled)
        {
            stepper_axis_tick(&g_left_axis);
            stepper_axis_tick(&g_right_axis);
        }
    }
}

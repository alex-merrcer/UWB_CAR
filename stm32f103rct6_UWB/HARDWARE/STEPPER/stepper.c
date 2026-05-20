/*
 * ============================================================================
 * 文件名：stepper.c
 * ============================================================================
 * 【文件功能】双步进电机执行层实现（含轮速 PI 闭环）
 * 【在系统中的角色】
 *   接收 navigator 下发的 MotorSetpoint（线速度 + 角速度），
 *   通过差速驱动公式转换为左右轮目标步频，
 *   在 TIM2 中断中用相位累加器生成 STEP 脉冲，
 *   在 stepper_process() 中用 PI 控制器修正轮速误差。
 * 【调用链】
 *   navigator → stepper_apply_motion() → 设置目标步频
 *   TIM2 中断 → stepper_axis_tick() → 相位累加 → 生成脉冲
 *   主循环 → stepper_process() → PI 闭环修正目标步频
 * 【关键公式】
 *   差速驱动：left_v = linear - angular × (track_width/2)
 *            right_v = linear + angular × (track_width/2)
 *   步频换算：steps_per_s = velocity_mps × steps_per_rev × microsteps / (2π × wheel_radius)
 *   相位累加：phase += speed; if(phase >= TIM_HZ) → 发一个脉冲
 * ============================================================================
 */
#include "stepper.h"
#include "app_config.h"
#include "drive_hw.h"

/* TIM2 中断频率 = 72MHz / (PSC+1) / (ARR+1) = 72M / 72 / 100 = 10kHz */
#define STEPPER_TIM_HZ  10000.0f   /* TIM2 中断频率，即脉冲生成的最高分辨率 */
#define STEPPER_TIM_PSC 71U        /* 预分频器：72 分频 */
#define STEPPER_TIM_ARR 99U        /* 自动重装载值：100 计数 */
#define STEPPER_PI_F    3.1415926f /* 圆周率，用于步频/速度换算 */

/*
 * 【结构体】StepperWheelPi_t — 单轮 PI 控制器参数
 * 【用途】根据编码器测量值修正步进脉冲频率，减小跟踪误差
 * 【字段说明】
 *   kp             — 比例增益（越大响应越快，但可能振荡）
 *   ki             — 积分增益（消除稳态误差）
 *   integral       — 积分累积值
 *   integral_limit — 积分限幅（防止积分饱和）
 */
typedef struct
{
    float kp;
    float ki;
    float integral;
    float integral_limit;
} StepperWheelPi_t;

/*
 * 【结构体】StepperAxis_t — 单轴步进电机运行时状态
 * 【用途】存储一个步进电机轴的所有硬件和控制状态
 * 【字段说明】
 *   step_port/step_pin   — STEP 脉冲引脚（GPIO 端口+引脚号）
 *   dir_port/dir_pin     — DIR 方向引脚
 *   position_steps       — 累计位置（步数，正=正转，负=反转）
 *   target_steps_per_s   — 目标步频（PI 修正后的值，由 stepper_process 写入）
 *   current_steps_per_s  — 当前步频（经加减速平滑后的实际值）
 *   phase_accumulator    — 相位累加器（DDS 脉冲生成核心）
 *   step_high_pending    — STEP 脉冲高电平待清除标志
 *   dir_inverted         — 方向反转标志（1=反转，用于校正安装方向）
 *   wheel_pi             — 轮速 PI 控制器实例
 */
typedef struct
{
    GPIO_TypeDef *step_port;
    uint16_t step_pin;
    GPIO_TypeDef *dir_port;
    uint16_t dir_pin;
    int32_t position_steps;       /* 累计步数位置 */
    float target_steps_per_s;     /* PI 修正后的目标步频 */
    float current_steps_per_s;    /* 经加减速平滑后的实际步频 */
    float phase_accumulator;      /* DDS 相位累加器 */
    uint8_t step_high_pending;    /* STEP 脉冲高电平待清除 */
    uint8_t dir_inverted;         /* 方向反转标志 */
    StepperWheelPi_t wheel_pi;    /* 轮速 PI 控制器 */
} StepperAxis_t;

/* 全局实例：左右两个轴、驱动器使能状态、状态快照 */
static StepperAxis_t g_left_axis;
static StepperAxis_t g_right_axis;
static uint8_t g_driver_enabled = 0U;   /* 0=禁用，1=使能 */
static StepperStatus_t g_stepper_status;

/*
 * 【函数】stepper_absf
 * 【功能】浮点数绝对值
 */
static float stepper_absf(float value)
{
    return (value < 0.0f) ? -value : value;
}

/*
 * 【函数】stepper_clampf
 * 【功能】浮点数限幅，将 value 钳制在 [min_value, max_value] 范围内
 */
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

/*
 * 【函数】stepper_steps_per_meter
 * 【功能】计算每米对应的步数（步频 ↔ 速度的换算系数）
 * 【公式】steps_per_meter = (steps_per_rev × microsteps) / (2π × wheel_radius)
 * 【说明】例如：200步/圈 × 16细分 / (2π × 0.03m) ≈ 16976 步/米
 */
static float stepper_steps_per_meter(void)
{
    const AppConfig_t *config = app_config_get();
    return (config->steps_per_rev * config->microsteps) /
           (2.0f * STEPPER_PI_F * config->wheel_radius_m);
}

/*
 * 【函数】stepper_pi_reset
 * 【功能】重置 PI 控制器积分累积值
 */
static void stepper_pi_reset(StepperAxis_t *axis)
{
    axis->wheel_pi.integral = 0.0f;
}

/*
 * 【函数】stepper_pi_apply
 * 【功能】PI 控制器计算，返回修正后的目标步频
 * 【参数】
 *   axis                — 轴实例
 *   target_steps_per_s  — 目标步频（来自上层运动指令）
 *   measured_steps_per_s — 编码器测量的实际步频
 *   dt_s                — 控制周期（秒）
 * 【算法】
 *   error = target - measured
 *   integral += error × ki × dt   （带限幅）
 *   correction = kp × error + integral
 *   return target + correction
 */
static float stepper_pi_apply(
    StepperAxis_t *axis,
    float target_steps_per_s,
    float measured_steps_per_s,
    float dt_s)
{
    float error = target_steps_per_s - measured_steps_per_s;
    float correction;

    /* 积分项累积，并做限幅防止积分饱和 */
    axis->wheel_pi.integral += error * axis->wheel_pi.ki * dt_s;
    if (axis->wheel_pi.integral > axis->wheel_pi.integral_limit)
    {
        axis->wheel_pi.integral = axis->wheel_pi.integral_limit;
    }
    if (axis->wheel_pi.integral < -axis->wheel_pi.integral_limit)
    {
        axis->wheel_pi.integral = -axis->wheel_pi.integral_limit;
    }

    /* PI 输出 = 比例项 + 积分项 */
    correction = (axis->wheel_pi.kp * error) + axis->wheel_pi.integral;
    return target_steps_per_s + correction;
}

/*
 * 【函数】stepper_set_direction
 * 【功能】设置步进电机方向引脚电平
 * 【参数】axis — 轴实例，forward — 1=正转，0=反转
 * 【说明】dir_inverted 用于校正安装方向：实际输出 = forward XOR dir_inverted
 */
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

/*
 * 【函数】stepper_timer_init
 * 【功能】初始化 TIM2 为 10kHz 中断，用于脉冲生成
 * 【配置】
 *   时钟源：APB1 = 36MHz，但 TIM2 时钟倍频到 72MHz
 *   预分频：72 分频 → 1MHz 计数频率
 *   周期：100 计数 → 10kHz 中断频率
 *   优先级：抢占=1, 子优先级=0（高于 UART4 的 2, 低于 CAN 的 0）
 */
static void stepper_timer_init(void)
{
    TIM_TimeBaseInitTypeDef tim_base_init_structure;
    NVIC_InitTypeDef nvic_init_structure;

    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM2, ENABLE);

    /* 时基配置：72MHz / 72 / 100 = 10kHz */
    TIM_TimeBaseStructInit(&tim_base_init_structure);
    tim_base_init_structure.TIM_Prescaler = STEPPER_TIM_PSC;   /* 72 分频 */
    tim_base_init_structure.TIM_Period = STEPPER_TIM_ARR;      /* 100 计数 */
    tim_base_init_structure.TIM_CounterMode = TIM_CounterMode_Up;
    tim_base_init_structure.TIM_ClockDivision = TIM_CKD_DIV1;
    TIM_TimeBaseInit(TIM2, &tim_base_init_structure);

    /* 使能更新中断 */
    TIM_ClearITPendingBit(TIM2, TIM_IT_Update);
    TIM_ITConfig(TIM2, TIM_IT_Update, ENABLE);

    /* NVIC 配置：抢占优先级 1，子优先级 0 */
    nvic_init_structure.NVIC_IRQChannel = TIM2_IRQn;
    nvic_init_structure.NVIC_IRQChannelPreemptionPriority = 1U;
    nvic_init_structure.NVIC_IRQChannelSubPriority = 0U;
    nvic_init_structure.NVIC_IRQChannelCmd = ENABLE;
    NVIC_Init(&nvic_init_structure);

    /* 启动定时器 */
    TIM_Cmd(TIM2, ENABLE);
}

/*
 * 【函数】stepper_gpio_init
 * 【功能】初始化步进电机控制引脚（STEP、DIR、ENABLE）
 * 【引脚分配】（全部在 GPIOC 上）
 *   左轮 STEP = PC0, 左轮 DIR = PC1
 *   右轮 STEP = PC2, 右轮 DIR = PC3
 *   驱动器使能 ENABLE = PC4（低电平有效）
 * 【初始状态】
 *   STEP/DIR 引脚拉低，ENABLE 拉高（禁用驱动器）
 */
static void stepper_gpio_init(void)
{
    GPIO_InitTypeDef gpio_init_structure;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOC, ENABLE);

    /* 5 个引脚全部配置为推挽输出，50MHz */
    gpio_init_structure.GPIO_Pin =
        DRIVE_LEFT_STEP_PIN | DRIVE_LEFT_DIR_PIN |
        DRIVE_RIGHT_STEP_PIN | DRIVE_RIGHT_DIR_PIN |
        DRIVE_ENABLE_PIN;
    gpio_init_structure.GPIO_Speed = GPIO_Speed_50MHz;
    gpio_init_structure.GPIO_Mode = GPIO_Mode_Out_PP;
    GPIO_Init(DRIVE_STEP_GPIO_PORT, &gpio_init_structure);

    /* 初始状态：STEP/DIR 低电平，ENABLE 高电平（禁用） */
    GPIO_ResetBits(
        DRIVE_STEP_GPIO_PORT,
        DRIVE_LEFT_STEP_PIN | DRIVE_LEFT_DIR_PIN |
        DRIVE_RIGHT_STEP_PIN | DRIVE_RIGHT_DIR_PIN);
    GPIO_SetBits(DRIVE_STEP_GPIO_PORT, DRIVE_ENABLE_PIN);
}

/*
 * 【函数】stepper_axis_tick
 * 【功能】单轴脉冲生成核心逻辑（在 TIM2 中断中调用）
 * 【算法 — DDS（直接数字频率合成）】
 *   1. 加减速平滑：current 向 target 逐步靠拢，每次最多变化 ramp_delta
 *   2. 速度死区：|current| < 1.0 步/秒时视为停止
 *   3. 设置方向引脚
 *   4. 相位累加：phase += |speed|；当 phase >= TIM_HZ 时发出一个脉冲
 *      phase -= TIM_HZ（保留余量，保证频率精确）
 *   5. 更新位置计数
 * 【参数】axis — 轴实例（左轮或右轮）
 */
static void stepper_axis_tick(StepperAxis_t *axis)
{
    const AppConfig_t *config = app_config_get();
    /* 每个中断周期允许的最大速度变化量 = 加速度 / 中断频率 */
    float ramp_delta = config->stepper_accel_steps_s2 / STEPPER_TIM_HZ;
    float speed_steps_per_s;
    uint8_t forward;

    /*
     * 加减速平滑：current 逐步趋近 target
     * 步长 = ramp_delta，相当于以 stepper_accel_steps_s2 的加速度匀变速
     */
    if (axis->current_steps_per_s < axis->target_steps_per_s - ramp_delta)
    {
        axis->current_steps_per_s += ramp_delta;   /* 加速 */
    }
    else if (axis->current_steps_per_s > axis->target_steps_per_s + ramp_delta)
    {
        axis->current_steps_per_s -= ramp_delta;   /* 减速 */
    }
    else
    {
        axis->current_steps_per_s = axis->target_steps_per_s;   /* 已到位 */
    }

    /* 速度死区：低于 1 步/秒视为停止，避免低速抖动 */
    if (stepper_absf(axis->current_steps_per_s) < 1.0f)
    {
        axis->current_steps_per_s = 0.0f;
    }

    /* 速度为零时重置累加器并退出 */
    if (axis->current_steps_per_s == 0.0f)
    {
        axis->phase_accumulator = 0.0f;
        return;
    }

    /* 确定方向并设置 DIR 引脚 */
    forward = (axis->current_steps_per_s >= 0.0f) ? 1U : 0U;
    speed_steps_per_s = stepper_absf(axis->current_steps_per_s);
    stepper_set_direction(axis, forward);

    /*
     * DDS 相位累加器：
     * 累加器每 1/TIM_HZ 秒增加 speed 步，
     * 当累加器溢出（>= TIM_HZ）时，发出一个 STEP 脉冲。
     * 这样脉冲频率 = speed 步/秒，精度不受中断频率限制。
     */
    axis->phase_accumulator += speed_steps_per_s;
    if (axis->phase_accumulator >= STEPPER_TIM_HZ)
    {
        axis->phase_accumulator -= STEPPER_TIM_HZ;   /* 保留余量 */
        GPIO_SetBits(axis->step_port, axis->step_pin);   /* STEP 上升沿 */
        axis->step_high_pending = 1U;   /* 标记需要在下次中断拉低 */
        axis->position_steps += forward ? 1 : -1;   /* 更新位置计数 */
    }
}

/*
 * 【函数】stepper_init
 * 【功能】初始化整个步进电机子系统
 * 【执行流程】
 *   1. 初始化 GPIO 引脚
 *   2. 配置左右轴参数（引脚、PI 增益、方向反转等）
 *   3. 清零状态快照
 *   4. 调用 tmc2209_init() 配置驱动器芯片
 *   5. 启动 TIM2 中断
 */
void stepper_init(void)
{
    stepper_gpio_init();

    /* ---- 左轴初始化 ---- */
    g_left_axis.step_port = DRIVE_STEP_GPIO_PORT;
    g_left_axis.step_pin = DRIVE_LEFT_STEP_PIN;
    g_left_axis.dir_port = DRIVE_STEP_GPIO_PORT;
    g_left_axis.dir_pin = DRIVE_LEFT_DIR_PIN;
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

    /* ---- 右轴初始化 ---- */
    g_right_axis.step_port = DRIVE_STEP_GPIO_PORT;
    g_right_axis.step_pin = DRIVE_RIGHT_STEP_PIN;
    g_right_axis.dir_port = DRIVE_STEP_GPIO_PORT;
    g_right_axis.dir_pin = DRIVE_RIGHT_DIR_PIN;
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

    /* 状态快照清零 */
    g_stepper_status.left_command_steps_per_s = 0.0f;
    g_stepper_status.right_command_steps_per_s = 0.0f;
    g_stepper_status.left_drive_steps_per_s = 0.0f;
    g_stepper_status.right_drive_steps_per_s = 0.0f;
    g_stepper_status.left_measured_steps_per_s = 0.0f;
    g_stepper_status.right_measured_steps_per_s = 0.0f;
    g_stepper_status.enabled = 0U;

    /* 配置 TMC2209 驱动器芯片（通过 USART3） */
    tmc2209_init();
    /* 启动 TIM2 中断（10kHz 脉冲生成） */
    stepper_timer_init();
}

/*
 * 【函数】stepper_enable
 * 【功能】使能步进驱动器（ENABLE 引脚拉低，TMC2209 低电平有效）
 */
void stepper_enable(void)
{
    GPIO_ResetBits(DRIVE_STEP_GPIO_PORT, DRIVE_ENABLE_PIN);
    g_driver_enabled = 1U;
}

/*
 * 【函数】stepper_disable
 * 【功能】禁用步进驱动器（ENABLE 引脚拉高）
 */
void stepper_disable(void)
{
    GPIO_SetBits(DRIVE_STEP_GPIO_PORT, DRIVE_ENABLE_PIN);
    g_driver_enabled = 0U;
}

/*
 * 【函数】stepper_process
 * 【功能】轮速闭环控制主函数（主循环中周期调用）
 * 【参数】
 *   now_ms           — 当前系统时间（毫秒）
 *   encoder_feedback — 编码器反馈数据（可为 NULL）
 * 【执行逻辑】
 *   1. 按 encoder_sample_period_ms 控制调用频率
 *   2. 同步 PI 参数（支持运行时调参）
 *   3. 读取编码器测量值
 *   4. 若指令为零则重置 PI 积分
 *   5. 若编码器数据就绪，用 PI 修正目标步频；否则直接使用指令值
 *   6. 限幅后写入轴的目标步频（由 TIM2 中断消费）
 *   7. 更新状态快照
 */
void stepper_process(uint32_t now_ms, const EncoderFeedback_t *encoder_feedback)
{
    const AppConfig_t *config = app_config_get();
    static uint32_t last_control_ms = 0U;
    float dt_s;
    float left_measured = 0.0f;
    float right_measured = 0.0f;
    float left_drive;
    float right_drive;

    /* 按采样周期控制调用频率，避免过于频繁 */
    if ((last_control_ms != 0U) &&
        ((now_ms - last_control_ms) < config->encoder_sample_period_ms))
    {
        return;
    }

    /* 计算实际控制周期（秒） */
    dt_s = (last_control_ms == 0U)
               ? (((float)config->encoder_sample_period_ms) / 1000.0f)
               : ((float)(now_ms - last_control_ms) / 1000.0f);
    if (dt_s <= 0.0f)
    {
        dt_s = ((float)config->encoder_sample_period_ms) / 1000.0f;
    }
    last_control_ms = now_ms;

    /* 同步 PI 参数（支持运行时通过遥测调参） */
    g_left_axis.wheel_pi.kp = config->wheel_speed_kp;
    g_left_axis.wheel_pi.ki = config->wheel_speed_ki;
    g_left_axis.wheel_pi.integral_limit = config->wheel_speed_integral_limit;
    g_right_axis.wheel_pi.kp = config->wheel_speed_kp;
    g_right_axis.wheel_pi.ki = config->wheel_speed_ki;
    g_right_axis.wheel_pi.integral_limit = config->wheel_speed_integral_limit;
    g_left_axis.dir_inverted = (uint8_t)(config->left_motor_reverse ? 1U : 0U);
    g_right_axis.dir_inverted = (uint8_t)(config->right_motor_reverse ? 1U : 0U);

    /* 读取编码器测量值 */
    if ((encoder_feedback != 0) && encoder_feedback->ready)
    {
        left_measured = encoder_feedback->left_steps_per_s;
        right_measured = encoder_feedback->right_steps_per_s;
    }

    /* 指令为零时重置 PI 积分，防止积分项残留导致缓慢漂移 */
    if ((g_stepper_status.left_command_steps_per_s == 0.0f) &&
        (g_stepper_status.right_command_steps_per_s == 0.0f))
    {
        stepper_pi_reset(&g_left_axis);
        stepper_pi_reset(&g_right_axis);
        g_left_axis.target_steps_per_s = 0.0f;
        g_right_axis.target_steps_per_s = 0.0f;
    }

    /* PI 闭环修正：有编码器数据时用 PI，否则开环直通 */
    if ((encoder_feedback != 0) && encoder_feedback->ready)
    {
        left_drive = stepper_pi_apply(
            &g_left_axis,
            g_stepper_status.left_command_steps_per_s,
            left_measured,
            dt_s);
        right_drive = stepper_pi_apply(
            &g_right_axis,
            g_stepper_status.right_command_steps_per_s,
            right_measured,
            dt_s);
    }
    else
    {
        /* 无编码器数据，开环运行 */
        left_drive = g_stepper_status.left_command_steps_per_s;
        right_drive = g_stepper_status.right_command_steps_per_s;
    }

    /* 限幅到最大轮速，写入轴的目标步频（TIM2 中断会消费） */
    g_left_axis.target_steps_per_s = stepper_clampf(
        left_drive,
        -config->max_wheel_linear_mps * stepper_steps_per_meter(),
        config->max_wheel_linear_mps * stepper_steps_per_meter());
    g_right_axis.target_steps_per_s = stepper_clampf(
        right_drive,
        -config->max_wheel_linear_mps * stepper_steps_per_meter(),
        config->max_wheel_linear_mps * stepper_steps_per_meter());

    /* 更新状态快照 */
    g_stepper_status.left_measured_steps_per_s = left_measured;
    g_stepper_status.right_measured_steps_per_s = right_measured;
    g_stepper_status.left_drive_steps_per_s = g_left_axis.target_steps_per_s;
    g_stepper_status.right_drive_steps_per_s = g_right_axis.target_steps_per_s;
    g_stepper_status.enabled = g_driver_enabled;
}

/*
 * 【函数】stepper_apply_motion
 * 【功能】接收运动指令，转换为左右轮目标步频
 * 【参数】command — MotorSetpoint 指针，包含 linear_mps（线速度）和 angular_rps（角速度）
 * 【差速驱动公式】
 *   左轮线速度 = 线速度 - 角速度 × (轮距/2)
 *   右轮线速度 = 线速度 + 角速度 × (轮距/2)
 * 【流程】
 *   1. 若 command 为 NULL，执行停车
 *   2. 若驱动器未使能，先使能
 *   3. 差速公式计算左右轮线速度
 *   4. 限幅到最大轮速
 *   5. 换算为步频并存储到状态快照
 */
void stepper_apply_motion(const MotorSetpoint *command)
{
    float left_linear_mps;
    float right_linear_mps;
    float steps_per_meter = stepper_steps_per_meter();
    const AppConfig_t *config = app_config_get();
    float max_wheel_steps_s = config->max_wheel_linear_mps * steps_per_meter;

    /* 空指针保护：执行停车 */
    if (command == 0)
    {
        stepper_stop();
        return;
    }

    /* 驱动器未使能时自动使能 */
    if (!g_driver_enabled)
    {
        stepper_enable();
    }

    /* 差速驱动公式：将线速度+角速度分解为左右轮线速度 */
    left_linear_mps =
        command->linear_mps - (command->angular_rps * (config->track_width_m * 0.5f));
    right_linear_mps =
        command->linear_mps + (command->angular_rps * (config->track_width_m * 0.5f));

    /* 限幅到最大允许轮速 */
    left_linear_mps = stepper_clampf(
        left_linear_mps,
        -config->max_wheel_linear_mps,
        config->max_wheel_linear_mps);
    right_linear_mps = stepper_clampf(
        right_linear_mps,
        -config->max_wheel_linear_mps,
        config->max_wheel_linear_mps);

    /* 线速度(m/s) → 步频(steps/s)，限幅后存入状态快照 */
    g_stepper_status.left_command_steps_per_s = stepper_clampf(
        left_linear_mps * steps_per_meter,
        -max_wheel_steps_s,
        max_wheel_steps_s);
    g_stepper_status.right_command_steps_per_s = stepper_clampf(
        right_linear_mps * steps_per_meter,
        -max_wheel_steps_s,
        max_wheel_steps_s);
    g_stepper_status.enabled = command->enabled;
}

/*
 * 【函数】stepper_stop
 * 【功能】正常停车（零速指令，带加减速平滑）
 * 【说明】设置指令为零，TIM2 中断中的加减速逻辑会自动减速到停止
 */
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

/*
 * 【函数】stepper_emergency_stop
 * 【功能】紧急停车（立即停止，中断级安全）
 * 【说明】
 *   关中断 → 清零所有速度和状态 → 拉低 STEP 引脚 → 开中断 → 调用 stepper_stop
 *   用于碰撞检测、安全超时等需要立即停止的场景
 */
void stepper_emergency_stop(void)
{
    INTX_DISABLE();   /* 关全局中断，防止 TIM2 中断在此期间修改状态 */

    g_left_axis.target_steps_per_s = 0.0f;
    g_right_axis.target_steps_per_s = 0.0f;
    g_left_axis.current_steps_per_s = 0.0f;   /* 跳过加减速，直接清零 */
    g_right_axis.current_steps_per_s = 0.0f;
    g_left_axis.phase_accumulator = 0.0f;
    g_right_axis.phase_accumulator = 0.0f;
    g_left_axis.step_high_pending = 0U;
    g_right_axis.step_high_pending = 0U;

    /* 强制拉低 STEP 引脚，确保不会有多余脉冲 */
    GPIO_ResetBits(DRIVE_STEP_GPIO_PORT, DRIVE_LEFT_STEP_PIN | DRIVE_RIGHT_STEP_PIN);

    INTX_ENABLE();   /* 恢复中断 */

    stepper_stop();   /* 清理状态快照和 PI 积分 */
}

/*
 * 【函数】differential_drive
 * 【功能】差速驱动便捷接口（供 navigator 直接调用）
 * 【参数】linear_vel — 线速度(m/s)，angular_vel — 角速度(rad/s)
 * 【说明】封装 stepper_apply_motion，自动判断是否需要使能
 */
void differential_drive(float linear_vel, float angular_vel)
{
    MotorSetpoint command;

    command.linear_mps = linear_vel;
    command.angular_rps = angular_vel;
    command.left_steps_per_s = 0.0f;   /* 未使用，由差速公式计算 */
    command.right_steps_per_s = 0.0f;
    /* 速度足够小时禁用驱动器，节省功耗 */
    command.enabled =
        ((stepper_absf(linear_vel) > 0.0001f) ||
         (stepper_absf(angular_vel) > 0.0001f))
            ? 1U
            : 0U;
    stepper_apply_motion(&command);
}

/* ---- 位置和速度查询接口 ---- */

/*
 * 【函数】stepper_get_left_pos / stepper_get_right_pos
 * 【功能】获取左右轮累计步数位置
 * 【说明】正=正转，负=反转；可用于里程计推算
 */
int32_t stepper_get_left_pos(void)
{
    return g_left_axis.position_steps;
}

int32_t stepper_get_right_pos(void)
{
    return g_right_axis.position_steps;
}

/*
 * 【函数】stepper_get_left_steps_per_s / stepper_get_right_steps_per_s
 * 【功能】获取左右轮当前实际步频（经加减速平滑后的值）
 */
float stepper_get_left_steps_per_s(void)
{
    return g_left_axis.current_steps_per_s;
}

float stepper_get_right_steps_per_s(void)
{
    return g_right_axis.current_steps_per_s;
}

/*
 * 【函数】stepper_get_status
 * 【功能】获取步进电机状态快照指针
 * 【返回】指向全局 StepperStatus_t 的常量指针
 */
const StepperStatus_t *stepper_get_status(void)
{
    return &g_stepper_status;
}

/*
 * 【函数】TIM2_IRQHandler
 * 【功能】TIM2 更新中断服务函数（10kHz 调用频率）
 * 【执行逻辑】
 *   1. 清除中断标志
 *   2. 若有 STEP 脉冲高电平待清除，拉低 STEP 引脚（生成脉冲下降沿）
 *   3. 若驱动器使能，调用 stepper_axis_tick 生成下一个脉冲
 * 【说明】
 *   STEP 脉冲宽度 = 1 个中断周期 = 100μs
 *   先拉低再拉高，保证最小脉冲宽度
 */
void TIM2_IRQHandler(void)
{
    if (TIM_GetITStatus(TIM2, TIM_IT_Update) != RESET)
    {
        TIM_ClearITPendingBit(TIM2, TIM_IT_Update);

        /* 清除上一轮的 STEP 高电平（脉冲下降沿） */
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

        /* 驱动器使能时，执行脉冲生成逻辑 */
        if (g_driver_enabled)
        {
            stepper_axis_tick(&g_left_axis);
            stepper_axis_tick(&g_right_axis);
        }
    }
}

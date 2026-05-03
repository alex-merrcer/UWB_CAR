#include "stepper.h"
#include "delay.h"

/* Motor instances */
static StepperMotor_t motor_left;
static StepperMotor_t motor_right;

/* Timing for step pulse generation */
static uint32_t last_step_time = 0;
#define STEP_INTERVAL_MS  1  /* Minimum interval between step pulses */

void stepper_init(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;

    /* Enable GPIOC clock */
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOC, ENABLE);

    /* Configure STEP, DIR, EN pins */
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_0 | GPIO_Pin_1 | GPIO_Pin_2 | GPIO_Pin_3 | GPIO_Pin_4;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_Out_PP;
    GPIO_Init(GPIOC, &GPIO_InitStructure);

    /* Default state: EN high (disabled), STEP/DIR low */
    GPIO_SetBits(GPIOC, GPIO_Pin_4);     /* EN = high (disabled) */
    GPIO_ResetBits(GPIOC, GPIO_Pin_0 | GPIO_Pin_1 | GPIO_Pin_2 | GPIO_Pin_3);

    /* Left motor */
    motor_left.step_port = GPIOC;
    motor_left.step_pin = GPIO_Pin_0;
    motor_left.dir_port = GPIOC;
    motor_left.dir_pin = GPIO_Pin_1;
    motor_left.position = 0;
    motor_left.target_pos = 0;
    motor_left.speed = 0;
    motor_left.direction = 0;

    /* Right motor */
    motor_right.step_port = GPIOC;
    motor_right.step_pin = GPIO_Pin_2;
    motor_right.dir_port = GPIOC;
    motor_right.dir_pin = GPIO_Pin_3;
    motor_right.position = 0;
    motor_right.target_pos = 0;
    motor_right.speed = 0;
    motor_right.direction = 0;

    /* Initialize TMC2209 via UART */
    tmc2209_init();
}

void stepper_enable(void)
{
    GPIO_ResetBits(GPIOC, GPIO_Pin_4);  /* EN = low (enabled) */
}

void stepper_disable(void)
{
    GPIO_SetBits(GPIOC, GPIO_Pin_4);    /* EN = high (disabled) */
}

static void step_once(StepperMotor_t *motor)
{
    GPIO_SetBits(motor->step_port, motor->step_pin);
    delay_us(2);
    GPIO_ResetBits(motor->step_port, motor->step_pin);
}

static void set_direction(StepperMotor_t *motor, uint8_t dir)
{
    motor->direction = dir;
    if (dir)
        GPIO_SetBits(motor->dir_port, motor->dir_pin);
    else
        GPIO_ResetBits(motor->dir_port, motor->dir_pin);
}

/* Convert linear+angular velocity to left/right wheel speeds (steps/sec) */
void differential_drive(float linear_vel, float angular_vel)
{
    /* Wheel track = 0.2m (200mm), wheel radius = 0.034m (34mm) */
    /* Steps per revolution = 200 * 16 (16 microsteps) = 3200 */
    /* Circumference = 2 * pi * 0.034 = 0.2136m */
    /* Steps per meter = 3200 / 0.2136 = 14981 */
    #define WHEEL_TRACK_M   0.2f
    #define STEPS_PER_M     14981.0f

    float half_track = WHEEL_TRACK_M / 2.0f;
    float left_vel = linear_vel - angular_vel * half_track;
    float right_vel = linear_vel + angular_vel * half_track;

    int16_t left_steps = (int16_t)(left_vel * STEPS_PER_M);
    int16_t right_steps = (int16_t)(right_vel * STEPS_PER_M);

    /* Set left motor */
    if (left_steps >= 0) {
        set_direction(&motor_left, 0);
        motor_left.speed = left_steps;
    } else {
        set_direction(&motor_left, 1);
        motor_left.speed = -left_steps;
    }

    /* Set right motor */
    if (right_steps >= 0) {
        set_direction(&motor_right, 0);
        motor_right.speed = right_steps;
    } else {
        set_direction(&motor_right, 1);
        motor_right.speed = -right_steps;
    }
}

/* Called from main loop — generates step pulses based on speed */
void stepper_process(void)
{
    uint32_t now = millis();

    if (now - last_step_time < STEP_INTERVAL_MS)
        return;

    last_step_time = now;

    /* Left motor */
    if (motor_left.speed > 0) {
        step_once(&motor_left);
        if (motor_left.direction)
            motor_left.position--;
        else
            motor_left.position++;
    }

    /* Right motor */
    if (motor_right.speed > 0) {
        step_once(&motor_right);
        if (motor_right.direction)
            motor_right.position--;
        else
            motor_right.position++;
    }
}

void stepper_stop(void)
{
    motor_left.speed = 0;
    motor_right.speed = 0;
}

int32_t stepper_get_left_pos(void)
{
    return motor_left.position;
}

int32_t stepper_get_right_pos(void)
{
    return motor_right.position;
}

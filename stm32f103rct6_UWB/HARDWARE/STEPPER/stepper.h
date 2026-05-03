#ifndef __STEPPER_H
#define __STEPPER_H

#include "sys.h"
#include "tmc2209.h"
#include "delay.h"

typedef struct {
    GPIO_TypeDef* step_port;
    uint16_t step_pin;
    GPIO_TypeDef* dir_port;
    uint16_t dir_pin;
    int32_t position;       /* Current position in steps */
    int32_t target_pos;     /* Target position */
    uint16_t speed;         /* Speed in steps/second */
    uint8_t direction;      /* 0=CW, 1=CCW */
} StepperMotor_t;

void stepper_init(void);
void stepper_enable(void);
void stepper_disable(void);
void stepper_process(void);
void stepper_stop(void);
void differential_drive(float linear_vel, float angular_vel);
int32_t stepper_get_left_pos(void);
int32_t stepper_get_right_pos(void);

#endif

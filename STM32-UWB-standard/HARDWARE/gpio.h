#ifndef __GPIO_H
#define __GPIO_H

#include "stm32f4xx.h"

/* DW1000 pins */
#define DW_RESET_Pin        GPIO_Pin_0
#define DW_RESET_GPIO_Port  GPIOA
#define DW_NSS_Pin          GPIO_Pin_4
#define DW_NSS_GPIO_Port    GPIOA
#define DW_IRQn_Pin         GPIO_Pin_5
#define DW_IRQn_GPIO_Port   GPIOB

/* DIP Switches */
#define SW1_Pin             GPIO_Pin_15
#define SW2_Pin             GPIO_Pin_14
#define SW3_Pin             GPIO_Pin_13
#define SW4_Pin             GPIO_Pin_12
#define SW5_Pin             GPIO_Pin_11
#define SW6_Pin             GPIO_Pin_10
#define SW7_Pin             GPIO_Pin_2
#define SW8_Pin             GPIO_Pin_1
#define SW_GPIO_Port        GPIOB

/* LEDs */
#define LED1_Pin            GPIO_Pin_15
#define LED1_GPIO_Port      GPIOA
#define LED2_Pin            GPIO_Pin_4
#define LED2_GPIO_Port      GPIOB
#define LED3_Pin            GPIO_Pin_3
#define LED3_GPIO_Port      GPIOB

void GPIO_Configuration(void);

#endif

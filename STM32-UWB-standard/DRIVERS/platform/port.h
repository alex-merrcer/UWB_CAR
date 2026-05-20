/*
 * ============================================================================
 * 文件名：port.h
 * ============================================================================
 * 【文件功能】平台适配层头文件，定义硬件引脚别名、宏和接口声明
 * 【在系统中的角色】被所有需要访问硬件的文件包含，提供统一的硬件抽象接口
 * 【关键定义】
 *   - DW1000 引脚别名：IRQ、RST、CS
 *   - 拨码开关引脚：SW_1 ~ SW_8
 *   - SPI 片选宏：port_SPIx_set/clear_chip_select
 *   - 接口声明：复位、唤醒、中断控制、时钟获取等
 * ============================================================================
 */
#ifndef PORT_H_
#define PORT_H_

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include <string.h>
#include <math.h>
#include "compiler.h"
#include "stm32f4xx.h"
#include "gpio.h"
#include "led.h"
#include "spi.h"

#ifndef TRUE
#define TRUE  1
#endif
#ifndef FALSE
#define FALSE 0
#endif

#define BUFFLEN  (64)
#define BUF_SIZE (64)

typedef uint64_t uint64;
typedef int64_t  int64;

/* EXTI IRQ line for DW1000 interrupt */
#define DECAIRQ_EXTI_IRQn   (EXTI9_5_IRQn)

/* DW1000 reset and IRQ pin aliases */
#define DW1000_RSTn         DW_RESET_Pin
#define DW1000_RSTn_GPIO    DW_RESET_GPIO_Port
#define DECAIRQ             DW_IRQn_Pin
#define DECAIRQ_GPIO        DW_IRQn_GPIO_Port

/* DIP switch aliases */
#define SW_1  SW1_Pin
#define SW_2  SW2_Pin
#define SW_3  SW3_Pin
#define SW_4  SW4_Pin
#define SW_5  SW5_Pin
#define SW_6  SW6_Pin
#define SW_7  SW7_Pin
#define SW_8  SW8_Pin
#define SW_GPIO SW_GPIO_Port

/* SPI chip select macros */
#define port_SPIx_set_chip_select()     GPIO_SetBits(DW_NSS_GPIO_Port, DW_NSS_Pin)
#define port_SPIx_clear_chip_select()   GPIO_ResetBits(DW_NSS_GPIO_Port, DW_NSS_Pin)

void Sleep(uint32_t Delay);
unsigned long portGetTickCnt(void);

int switch_is_on(uint16_t GPIOpin);

void port_wakeup_dw1000(void);
void port_wakeup_dw1000_fast(void);

void port_set_dw1000_slowrate(void);
void port_set_dw1000_fastrate(void);

void process_dwRSTn_irq(void);
void process_deca_irq(void);

void port_peripherals_init(void);
void setup_DW1000RSTnIRQ(int enable);
void reset_DW1000(void);

ITStatus EXTI_GetITEnStatus(uint32_t x);

uint32_t port_GetEXT_IRQStatus(void);
uint32_t port_CheckEXT_IRQ(void);
void port_DisableEXT_IRQ(void);
void port_EnableEXT_IRQ(void);

#ifdef __cplusplus
}
#endif

#endif

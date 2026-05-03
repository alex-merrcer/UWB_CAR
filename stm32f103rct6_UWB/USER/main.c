#include "delay.h"
#include "sys.h"
#include "adc.h"
#include "gy95.h"
#include "sensor_data.h"
#include "kalman_filter.h"
#include "uwb_driver.h"
#include "pid_controller.h"
#include "can.h"
#include "uwb_can.h"
#include "board.h"
#include "usart2.h"
#include "stepper.h"
#include "wireless.h"

int main(void)
{
    delay_init();
    SystemInit();
    NVIC_PriorityGroupConfig(NVIC_PriorityGroup_4);
    Adc_Init();

    /* Initialize modules */
    sensor_data_init();
    I2C_GY95_GPIO_Config();
    Gy_Init();
    GY95_start();
    usart2_init(115200);
    uart4_init(115200);
    board_init();
    uwb_can_init();
    motion_control_init();
    stepper_init();
    wireless_init();

    while(1)
    {
        uwb_can_process();
        sensor_process();
        nav_process();
        motor_process();
        wireless_process();
    }
}

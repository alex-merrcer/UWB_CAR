#include "tmc2209.h"
#include "usart2.h"
#include "delay.h"

/* TMC2209 UART write register frame:
 * [0x05][ADDR][REG][DATA0][DATA1][DATA2][DATA3][CRC]
 * CRC = (addr ^ reg ^ data0 ^ data1 ^ data2 ^ data3) & 0xFF
 */

static uint8_t tmc2209_calc_crc(uint8_t *data, uint8_t len)
{
    uint8_t crc = 0;
    for (uint8_t i = 0; i < len; i++)
        crc ^= data[i];
    return crc & 0xFF;
}

static void tmc2209_write_reg(uint8_t slave_addr, uint8_t reg, uint32_t data)
{
    uint8_t buf[8];
    buf[0] = 0x05;
    buf[1] = slave_addr;
    buf[2] = reg | 0x80;  /* Write: set bit 7 */
    buf[3] = (data >> 24) & 0xFF;
    buf[4] = (data >> 16) & 0xFF;
    buf[5] = (data >> 8) & 0xFF;
    buf[6] = data & 0xFF;
    buf[7] = tmc2209_calc_crc(buf, 7);

    for (uint8_t i = 0; i < 8; i++) {
        USART_SendData(USART3, buf[i]);
        while(USART_GetFlagStatus(USART3, USART_FLAG_TC) != SET);
    }
}

void tmc2209_init(void)
{
    /* Init USART3 for TMC2209 UART (PB10=TX, PB11=RX, 115200 baud) */
    GPIO_InitTypeDef GPIO_InitStructure;
    USART_InitTypeDef USART_InitStructure;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_USART3, ENABLE);

    /* PB10 - USART3 TX */
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_10;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF_PP;
    GPIO_Init(GPIOB, &GPIO_InitStructure);

    /* PB11 - USART3 RX */
    GPIO_InitStructure.GPIO_Pin = GPIO_Pin_11;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IN_FLOATING;
    GPIO_Init(GPIOB, &GPIO_InitStructure);

    USART_InitStructure.USART_BaudRate = 115200;
    USART_InitStructure.USART_WordLength = USART_WordLength_8b;
    USART_InitStructure.USART_StopBits = USART_StopBits_1;
    USART_InitStructure.USART_Parity = USART_Parity_No;
    USART_InitStructure.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    USART_InitStructure.USART_Mode = USART_Mode_Tx;  /* TX only for config */
    USART_Init(USART3, &USART_InitStructure);
    USART_Cmd(USART3, ENABLE);

    delay_ms(100);  /* Wait for TMC2209 to be ready */

    /* Configure motor driver 1 (slave addr 0x00) */
    /* IHOLD_IRUN: IHOLD=8, IRUN=16, IHOLDDELAY=1 */
    tmc2209_write_reg(0x00, 0x10, (1 << 16) | (16 << 8) | 8);
    /* CHOPCONF: microsteps=16 (MRES=0), TOFF=3, HSTRT=4 */
    tmc2209_write_reg(0x00, 0x6C, (0 << 24) | (4 << 4) | 3);
    /* TPWMTHRS: stealthChop threshold */
    tmc2209_write_reg(0x00, 0x13, 500);

    /* Configure motor driver 2 (slave addr 0x01) */
    tmc2209_write_reg(0x01, 0x10, (1 << 16) | (16 << 8) | 8);
    tmc2209_write_reg(0x01, 0x6C, (0 << 24) | (4 << 4) | 3);
    tmc2209_write_reg(0x01, 0x13, 500);

    delay_ms(50);

    /* USART3 will be reconfigured for wireless module after init */
    USART_Cmd(USART3, DISABLE);
}

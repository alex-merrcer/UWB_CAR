#include "e2prom.h"
#include "i2c.h"
#include "delay.h"

#define ADDR_PAGE0 0xA8

uint8_t e2prom_Init(void)
{
    return I2C1_IsDeviceReady(ADDR_PAGE0, 2000);
}

uint8_t e2prom_Write_Bytes(uint8_t page, uint16_t addr, uint8_t *data, uint16_t length)
{
    return I2C1_Mem_Write(page, (uint8_t)addr, data, length);
}

uint8_t e2prom_Read_Bytes(uint8_t page, uint16_t addr, uint8_t *data, uint16_t length)
{
    return I2C1_Mem_Read(page + 1, (uint8_t)addr, data, length);
}

int E2prom_Write(uint8_t addr, uint8_t *data_write, int len)
{
    if ((addr % 16) != 0)
        return 0;

    int ret = 0;
    int i = len / 16;
    int j = len % 16;

    while (i > 0)
    {
        ret = e2prom_Write_Bytes(ADDR_PAGE0, addr, data_write, 16);
        if (!ret) return 0;
        data_write += 16;
        addr += 16;
        i--;
        delay_ms(5); /* EEPROM write cycle time */
    }

    if (j > 0)
    {
        ret = e2prom_Write_Bytes(ADDR_PAGE0, addr, data_write, j);
        if (!ret) return 0;
    }

    return 1;
}

int E2prom_Read(uint8_t addr, uint8_t *data_read, int len)
{
    if ((len % 16) != 0)
        return 0;

    int i = len / 16;
    while (i > 0)
    {
        if (!e2prom_Read_Bytes(ADDR_PAGE0, addr, data_read, 16))
            return 0;
        data_read += 16;
        addr += 16;
        i--;
    }
    return 1;
}

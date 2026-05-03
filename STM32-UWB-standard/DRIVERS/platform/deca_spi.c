#include "deca_spi.h"
#include "deca_device_api.h"
#include "port.h"
#include "spi.h"
#include "gpio.h"

int openspi(void)
{
    return 0;
}

int closespi(void)
{
    return 0;
}

int writetospi(uint16_t headerLength,
               const uint8_t *headerBuffer,
               uint32_t bodyLength,
               const uint8_t *bodyBuffer)
{
    /* Wait for SPI ready */
    while (SPI_I2S_GetFlagStatus(SPI1, SPI_I2S_FLAG_BSY) != RESET);

    GPIO_ResetBits(DW_NSS_GPIO_Port, DW_NSS_Pin); /* CS low */

    /* Send header */
    while (headerLength--)
    {
        while (SPI_I2S_GetFlagStatus(SPI1, SPI_I2S_FLAG_TXE) == RESET);
        SPI_I2S_SendData(SPI1, *headerBuffer++);
        while (SPI_I2S_GetFlagStatus(SPI1, SPI_I2S_FLAG_RXNE) == RESET);
        (void)SPI_I2S_ReceiveData(SPI1);
    }

    /* Send body */
    while (bodyLength--)
    {
        while (SPI_I2S_GetFlagStatus(SPI1, SPI_I2S_FLAG_TXE) == RESET);
        SPI_I2S_SendData(SPI1, *bodyBuffer++);
        while (SPI_I2S_GetFlagStatus(SPI1, SPI_I2S_FLAG_RXNE) == RESET);
        (void)SPI_I2S_ReceiveData(SPI1);
    }

    GPIO_SetBits(DW_NSS_GPIO_Port, DW_NSS_Pin); /* CS high */

    return 0;
}

int readfromspi(uint16_t headerLength,
                const uint8_t *headerBuffer,
                uint32_t readlength,
                uint8_t *readBuffer)
{
    uint8_t spi_TmpBuffer[BUFFLEN];
    uint16_t total = headerLength + readlength;
    uint16_t i;

    assert_param(total < BUFFLEN);

    /* Wait for SPI ready */
    while (SPI_I2S_GetFlagStatus(SPI1, SPI_I2S_FLAG_BSY) != RESET);

    GPIO_ResetBits(DW_NSS_GPIO_Port, DW_NSS_Pin); /* CS low */

    /* Send header and receive all bytes */
    for (i = 0; i < total; i++)
    {
        while (SPI_I2S_GetFlagStatus(SPI1, SPI_I2S_FLAG_TXE) == RESET);
        SPI_I2S_SendData(SPI1, (i < headerLength) ? headerBuffer[i] : 0x00);
        while (SPI_I2S_GetFlagStatus(SPI1, SPI_I2S_FLAG_RXNE) == RESET);
        spi_TmpBuffer[i] = SPI_I2S_ReceiveData(SPI1);
    }

    GPIO_SetBits(DW_NSS_GPIO_Port, DW_NSS_Pin); /* CS high */

    /* Copy read data (skip header bytes) */
    memcpy(readBuffer, &spi_TmpBuffer[headerLength], readlength);

    return 0;
}

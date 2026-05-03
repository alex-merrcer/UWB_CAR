#include "spi.h"

void SPI1_Init(void)
{
    SPI_InitTypeDef SPI_InitStructure;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_SPI1, ENABLE);

    SPI_InitStructure.SPI_Direction = SPI_Direction_2Lines_FullDuplex;
    SPI_InitStructure.SPI_Mode = SPI_Mode_Master;
    SPI_InitStructure.SPI_DataSize = SPI_DataSize_8b;
    SPI_InitStructure.SPI_CPOL = SPI_CPOL_Low;
    SPI_InitStructure.SPI_CPHA = SPI_CPHA_1Edge;
    SPI_InitStructure.SPI_NSS = SPI_NSS_Soft;
    SPI_InitStructure.SPI_BaudRatePrescaler = SPI_BaudRatePrescaler_32; /* slow rate init */
    SPI_InitStructure.SPI_FirstBit = SPI_FirstBit_MSB;
    SPI_InitStructure.SPI_CRCPolynomial = 10;
    SPI_Init(SPI1, &SPI_InitStructure);

    SPI_Cmd(SPI1, ENABLE);
}

void SPI1_SetSlowRate(void)
{
    SPI_Cmd(SPI1, DISABLE);
    SPI1->CR1 &= ~SPI_CR1_BR;
    SPI1->CR1 |= SPI_BaudRatePrescaler_32; /* 84MHz/32 = 2.625MHz */
    SPI_Cmd(SPI1, ENABLE);
}

void SPI1_SetFastRate(void)
{
    SPI_Cmd(SPI1, DISABLE);
    SPI1->CR1 &= ~SPI_CR1_BR;
    SPI1->CR1 |= SPI_BaudRatePrescaler_4; /* 84MHz/4 = 21MHz */
    SPI_Cmd(SPI1, ENABLE);
}

uint8_t SPI1_ReadWriteByte(uint8_t txdata)
{
    while (SPI_I2S_GetFlagStatus(SPI1, SPI_I2S_FLAG_TXE) == RESET);
    SPI_I2S_SendData(SPI1, txdata);
    while (SPI_I2S_GetFlagStatus(SPI1, SPI_I2S_FLAG_RXNE) == RESET);
    return SPI_I2S_ReceiveData(SPI1);
}

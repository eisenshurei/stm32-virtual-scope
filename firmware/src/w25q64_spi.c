#include "w25q64_spi.h"
#include "stm32f10x.h"

static void cs_low(void)  { GPIO_ResetBits(GPIOB, GPIO_Pin_12); }
static void cs_high(void) { GPIO_SetBits(GPIOB, GPIO_Pin_12); }

static void spi_cs_delay(void)
{
    for (volatile uint32_t i = 0; i < 60u; i++) {
        __NOP();
    }
}

void w25q64_spi_init(void)
{
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_SPI2, ENABLE);

    GPIO_InitTypeDef gpio;
    /* PB12: software CS (idle high) */
    gpio.GPIO_Pin = GPIO_Pin_12;
    gpio.GPIO_Mode = GPIO_Mode_Out_PP;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOB, &gpio);
    cs_high();

    /* PB13 (SCK), PB15 (MOSI): AF push-pull */
    gpio.GPIO_Pin = GPIO_Pin_13 | GPIO_Pin_15;
    gpio.GPIO_Mode = GPIO_Mode_AF_PP;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOB, &gpio);

    /* PB14 (MISO): pull-up input so idle/unattached reads clean high */
    gpio.GPIO_Pin = GPIO_Pin_14;
    gpio.GPIO_Mode = GPIO_Mode_IPU;
    GPIO_Init(GPIOB, &gpio);

    SPI_I2S_DeInit(SPI2);
    SPI_InitTypeDef spi;
    SPI_StructInit(&spi);
    spi.SPI_Direction = SPI_Direction_2Lines_FullDuplex;
    spi.SPI_Mode = SPI_Mode_Master;
    spi.SPI_DataSize = SPI_DataSize_8b;
    spi.SPI_CPOL = SPI_CPOL_Low;       /* Mode 0 */
    spi.SPI_CPHA = SPI_CPHA_1Edge;     /* Mode 0 */
    spi.SPI_NSS = SPI_NSS_Soft;
    /* APB1 = 36 MHz / 256 = 140.625 kHz (crisp at 500 kSps & 1 MSps logic capture) */
    spi.SPI_BaudRatePrescaler = SPI_BaudRatePrescaler_256;
    spi.SPI_FirstBit = SPI_FirstBit_MSB;
    spi.SPI_CRCPolynomial = 7u;
    SPI_Init(SPI2, &spi);
    SPI_Cmd(SPI2, ENABLE);
}

static uint8_t spi2_xfer(uint8_t tx)
{
    while (SPI_I2S_GetFlagStatus(SPI2, SPI_I2S_FLAG_TXE) == RESET) {}
    SPI_I2S_SendData(SPI2, tx);
    while (SPI_I2S_GetFlagStatus(SPI2, SPI_I2S_FLAG_RXNE) == RESET) {}
    return (uint8_t)(SPI_I2S_ReceiveData(SPI2) & 0xFFu);
}

uint32_t w25q64_read_jedec_id(void)
{
    cs_low();
    spi_cs_delay();

    (void)spi2_xfer(0x9Fu); /* W25Q64 JEDEC ID command */
    uint8_t mfg  = spi2_xfer(0xFFu);
    uint8_t type = spi2_xfer(0xFFu);
    uint8_t cap  = spi2_xfer(0xFFu);

    spi_cs_delay();
    cs_high();

    return ((uint32_t)mfg << 16) | ((uint32_t)type << 8) | (uint32_t)cap;
}

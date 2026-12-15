#ifndef __W25Q64_SPI_H
#define __W25Q64_SPI_H

#include <stdint.h>

/*
 * Hardware SPI2 driver for W25Q64 SPI NOR Flash on GPIOB high pins:
 * - PB12 (Logic CH4): CS   (software NSS, active-low)
 * - PB13 (Logic CH5): SCK  (SPI2_SCK, Mode 0, ~140.6 kHz @ APB1/256)
 * - PB14 (Logic CH6): MISO (SPI2_MISO <- W25Q64 DO)
 * - PB15 (Logic CH7): MOSI (SPI2_MOSI -> W25Q64 DI)
 */

void w25q64_spi_init(void);

/* Execute JEDEC ID command (0x9F) and return 24-bit ID (Winbond W25Q64 = 0xEF4017). */
uint32_t w25q64_read_jedec_id(void);

#endif /* __W25Q64_SPI_H */

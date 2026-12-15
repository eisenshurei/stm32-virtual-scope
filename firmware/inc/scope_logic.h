#ifndef __SCOPE_LOGIC_H
#define __SCOPE_LOGIC_H

#include <stdint.h>
#include "FreeRTOS.h"
#include "semphr.h"

#define SCOPE_LOGIC_SAMPLES     2048u
#define SCOPE_LOGIC_MIN_RATE    10000u
#define SCOPE_LOGIC_MAX_RATE    1000000u

/* Configure PB8..PB15 and USART3 (PB10) for 8-channel logic capture. */
void scope_logic_init(uint32_t sample_rate_hz);

/* Update TIM2_UP DMA trigger rate for logic capture; returns achieved rate in Hz. */
uint32_t scope_logic_set_rate(uint32_t sample_rate_hz);

uint32_t scope_logic_get_rate(void);

/* Capture `count` byte snapshots of GPIOB high byte (PB8..PB15) into `buf`
 * using DMA1_Ch2 TC interrupt + binary semaphore. Returns 1 on success, 0 on timeout.
 */
int scope_logic_capture_block(uint8_t *buf, uint16_t count, int emit_demo_bus, SemaphoreHandle_t done_sem);

#endif /* __SCOPE_LOGIC_H */

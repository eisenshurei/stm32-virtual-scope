#ifndef __SCOPE_CAPTURE_H
#define __SCOPE_CAPTURE_H

#include <stdint.h>
#include "FreeRTOS.h"
#include "semphr.h"

#define SCOPE_CAPTURE_SAMPLES   1024u
#define SCOPE_MIN_SAMPLE_RATE   1000u
#define SCOPE_MAX_SAMPLE_RATE   500000u

/* Initialize TIM3 CH1 (PA6) 1 kHz 50% duty square wave for self-test. */
void scope_test_pwm_init(uint32_t freq_hz);

/* Initialize ADC1 (PA0 / CH0) + DMA1_Channel1 + TIM2_CH2 hardware trigger. */
void scope_capture_init(uint32_t sample_rate_hz);

/* Update TIM2 trigger frequency; returns actual achieved sample rate in Hz. */
uint32_t scope_capture_set_rate(uint32_t sample_rate_hz);

/* Query current actual sample rate in Hz. */
uint32_t scope_capture_get_rate(void);

/* Capture `count` samples using DMA1_Ch1 TC interrupt + binary semaphore (non-busy-wait).
 * Returns 1 on success, 0 on timeout.
 */
int scope_capture_block(uint16_t *buf, uint16_t count, SemaphoreHandle_t done_sem);

#endif /* __SCOPE_CAPTURE_H */

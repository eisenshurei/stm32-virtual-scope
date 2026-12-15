#ifndef __SCOPE_CAPTURE_H
#define __SCOPE_CAPTURE_H

#include <stdint.h>
#include "FreeRTOS.h"
#include "semphr.h"

#define SCOPE_CAPTURE_SAMPLES       1024u
#define SCOPE_CAPTURE_PRE_SAMPLES   256u  /* 25% pre-trigger history */
#define SCOPE_MIN_SAMPLE_RATE       1000u
#define SCOPE_MAX_SAMPLE_RATE       500000u

/* Initialize TIM3 CH1 (PA6) 1 kHz 50% duty square wave for self-test. */
void scope_test_pwm_init(uint32_t freq_hz);

/* Initialize ADC1 (PA0 / CH0) + DMA1_Ch1 + TIM2_CH2 + TIM4 post-trigger timer. */
void scope_capture_init(uint32_t sample_rate_hz);

/* Update TIM2 trigger frequency; returns actual achieved sample rate in Hz. */
uint32_t scope_capture_set_rate(uint32_t sample_rate_hz);

/* Query current actual sample rate in Hz. */
uint32_t scope_capture_get_rate(void);

/* Measure real analog supply rail VDDA in mV using internal VREFINT (1.20 V, ADC1_IN17). */
uint16_t scope_measure_vdda_mv(void);

/* Simple single-shot non-triggered capture (when HW trigger mode == OFF). */
int scope_capture_block(uint16_t *buf, uint16_t count, SemaphoreHandle_t done_sem);

/* Hardware-triggered Circular DMA capture with 25% pre-trigger history:
 * - Uses two-stage ADC_AnalogWatchdog (hysteresis arming -> exact edge trigger)
 *   + TIM4 one-shot 75% post-trigger stop so the trigger edge lands at out_buf[256].
 * - auto_timeout_ms: >0 for AUTO mode (returns latest rolling data on timeout),
 *                    0 for NORMAL mode (waits up to slice_ms and returns 0 if untriggered).
 * Returns 1 if a frame was produced in out_buf, 0 if NORMAL mode timed out without trigger.
 */
int scope_capture_hw_triggered(uint16_t *out_buf, uint16_t count,
                               uint8_t edge, uint16_t level_raw,
                               uint8_t is_normal_mode, uint32_t timeout_ms,
                               SemaphoreHandle_t done_sem);

/* Shared TIM4 one-shot post-trigger arming helper (used by both ADC & Logic HW triggers). */
void scope_post_timer_start(uint32_t sample_rate_hz, uint32_t post_samples,
                            uint8_t is_logic, SemaphoreHandle_t done_sem);

/* ISR hooks called from stm32f10x_it.c */
void scope_adc_awd_isr(void);
void scope_tim4_post_isr(void);

#endif /* __SCOPE_CAPTURE_H */

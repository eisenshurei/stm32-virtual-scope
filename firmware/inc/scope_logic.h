#ifndef __SCOPE_LOGIC_H
#define __SCOPE_LOGIC_H

#include <stdint.h>
#include "FreeRTOS.h"
#include "semphr.h"

#define SCOPE_LOGIC_SAMPLES         2048u
#define SCOPE_LOGIC_PRE_SAMPLES     512u  /* 25% pre-trigger history */
#define SCOPE_LOGIC_MIN_RATE        10000u
#define SCOPE_LOGIC_MAX_RATE        1000000u

/* Configure PB8..PB15 and USART3 (PB10) for 8-channel logic capture. */
void scope_logic_init(uint32_t sample_rate_hz);

/* Update TIM2_UP DMA trigger rate for logic capture; returns achieved rate in Hz. */
uint32_t scope_logic_set_rate(uint32_t sample_rate_hz);

uint32_t scope_logic_get_rate(void);

/* Capture `count` byte snapshots of GPIOB high byte (PB8..PB15) into `buf`
 * using DMA1_Ch2 TC interrupt + binary semaphore. Returns 1 on success, 0 on timeout.
 */
int scope_logic_capture_block(uint8_t *buf, uint16_t count, int emit_demo_bus, SemaphoreHandle_t done_sem);

/* Hardware-triggered Circular DMA passive capture on PB8 (CH0) via EXTI_Line8 + TIM4
 * with 25% (512-sample) pre-trigger history.
 */
int scope_logic_capture_hw_triggered(uint8_t *out_buf, uint16_t count,
                                     uint8_t edge, uint8_t is_normal_mode,
                                     uint32_t timeout_ms, SemaphoreHandle_t done_sem);

/* ISR hook called from EXTI9_5_IRQHandler */
void scope_logic_exti8_isr(void);

#endif /* __SCOPE_LOGIC_H */

#ifndef __STM32F10x_IT_H
#define __STM32F10x_IT_H

#include <stdint.h>
#include "FreeRTOS.h"
#include "semphr.h"
#include "task.h"

void NMI_Handler(void);
void HardFault_Handler(void);
void MemManage_Handler(void);
void BusFault_Handler(void);
void UsageFault_Handler(void);
void DebugMon_Handler(void);
void USART1_IRQHandler(void);
void DMA1_Channel1_IRQHandler(void);
void DMA1_Channel2_IRQHandler(void);
void DMA1_Channel4_IRQHandler(void);
void ADC1_2_IRQHandler(void);
void TIM4_IRQHandler(void);
void EXTI9_5_IRQHandler(void);
void USB_LP_CAN1_RX0_IRQHandler(void);

/* Bind RTOS synchronization objects used by ISRs */
void it_register_cmd_task(TaskHandle_t task_handle);
void it_register_dma_sem(SemaphoreHandle_t sem_handle);
void it_register_tx_sem(SemaphoreHandle_t sem_handle);

/* Pop one byte from USART1 RX ring buffer. Returns 1 if available, 0 if empty. */
int usart1_rx_pop(uint8_t *out);

#endif /* __STM32F10x_IT_H */

#include "stm32f10x_it.h"
#include "scope_capture.h"
#include "scope_logic.h"
#include "usb_cdc.h"
#include "stm32f10x.h"

#define RX_RING_MASK 63u /* 64-byte lock-free SPSC ring buffer */

static volatile uint8_t s_rx_ring[RX_RING_MASK + 1u];
static volatile uint8_t s_rx_head = 0;
static volatile uint8_t s_rx_tail = 0;

static TaskHandle_t s_cmd_task = NULL;
static SemaphoreHandle_t s_dma_sem = NULL;
static SemaphoreHandle_t s_tx_sem  = NULL;

void it_register_cmd_task(TaskHandle_t task_handle)
{
    s_cmd_task = task_handle;
}

void it_register_dma_sem(SemaphoreHandle_t sem_handle)
{
    s_dma_sem = sem_handle;
}

void it_register_tx_sem(SemaphoreHandle_t sem_handle)
{
    s_tx_sem = sem_handle;
}

void NMI_Handler(void) {}
void HardFault_Handler(void) { while (1) {} }
void MemManage_Handler(void) { while (1) {} }
void BusFault_Handler(void) { while (1) {} }
void UsageFault_Handler(void) { while (1) {} }
void DebugMon_Handler(void) {}

void USART1_IRQHandler(void)
{
    BaseType_t woken = pdFALSE;

    if (USART_GetITStatus(USART1, USART_IT_RXNE) != RESET) {
        uint8_t b = (uint8_t)(USART_ReceiveData(USART1) & 0xFFu);
        uint8_t next = (uint8_t)((s_rx_head + 1u) & RX_RING_MASK);
        if (next != s_rx_tail) {
            s_rx_ring[s_rx_head] = b;
            s_rx_head = next;
        }
        if (s_cmd_task != NULL) {
            vTaskNotifyGiveFromISR(s_cmd_task, &woken);
        }
    }
    if (USART_GetFlagStatus(USART1, USART_FLAG_ORE) != RESET) {
        (void)USART_ReceiveData(USART1);
    }

    portYIELD_FROM_ISR(woken);
}

void DMA1_Channel1_IRQHandler(void)
{
    BaseType_t woken = pdFALSE;
    if (DMA_GetITStatus(DMA1_IT_TC1) != RESET) {
        DMA_ClearITPendingBit(DMA1_IT_TC1);
        DMA_ITConfig(DMA1_Channel1, DMA_IT_TC, DISABLE);
        if (s_dma_sem != NULL) {
            xSemaphoreGiveFromISR(s_dma_sem, &woken);
        }
    }
    portYIELD_FROM_ISR(woken);
}

void DMA1_Channel2_IRQHandler(void)
{
    BaseType_t woken = pdFALSE;
    if (DMA_GetITStatus(DMA1_IT_TC2) != RESET) {
        DMA_ClearITPendingBit(DMA1_IT_TC2);
        DMA_ITConfig(DMA1_Channel2, DMA_IT_TC, DISABLE);
        if (s_dma_sem != NULL) {
            xSemaphoreGiveFromISR(s_dma_sem, &woken);
        }
    }
    portYIELD_FROM_ISR(woken);
}

void DMA1_Channel4_IRQHandler(void)
{
    BaseType_t woken = pdFALSE;
    if (DMA_GetITStatus(DMA1_IT_TC4) != RESET) {
        DMA_ClearITPendingBit(DMA1_IT_TC4);
        DMA_ITConfig(DMA1_Channel4, DMA_IT_TC, DISABLE);
        if (s_tx_sem != NULL) {
            xSemaphoreGiveFromISR(s_tx_sem, &woken);
        }
    }
    portYIELD_FROM_ISR(woken);
}

void ADC1_2_IRQHandler(void)
{
    scope_adc_awd_isr();
}

void TIM4_IRQHandler(void)
{
    scope_tim4_post_isr();
}

void EXTI9_5_IRQHandler(void)
{
    scope_logic_exti8_isr();
}

void USB_LP_CAN1_RX0_IRQHandler(void)
{
    usb_cdc_lp_isr();
}

int usart1_rx_pop(uint8_t *out)
{
    if (s_rx_tail == s_rx_head) {
        return 0;
    }
    *out = s_rx_ring[s_rx_tail];
    s_rx_tail = (uint8_t)((s_rx_tail + 1u) & RX_RING_MASK);
    return 1;
}

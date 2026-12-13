#include "stm32f10x_it.h"
#include "stm32f10x.h"

#define RX_RING_MASK 63u /* 64-byte ring buffer */

static volatile uint32_t s_tick_ms = 0;
static volatile uint8_t s_rx_ring[RX_RING_MASK + 1u];
static volatile uint8_t s_rx_head = 0;
static volatile uint8_t s_rx_tail = 0;

void NMI_Handler(void) {}
void HardFault_Handler(void) { while (1) {} }
void MemManage_Handler(void) { while (1) {} }
void BusFault_Handler(void) { while (1) {} }
void UsageFault_Handler(void) { while (1) {} }
void SVC_Handler(void) {}
void DebugMon_Handler(void) {}
void PendSV_Handler(void) {}

void SysTick_Handler(void)
{
    s_tick_ms++;
}

void USART1_IRQHandler(void)
{
    if (USART_GetITStatus(USART1, USART_IT_RXNE) != RESET) {
        uint8_t b = (uint8_t)(USART_ReceiveData(USART1) & 0xFFu);
        uint8_t next = (uint8_t)((s_rx_head + 1u) & RX_RING_MASK);
        if (next != s_rx_tail) {
            s_rx_ring[s_rx_head] = b;
            s_rx_head = next;
        }
    }
    /* Clear overrun error if it ever occurs */
    if (USART_GetFlagStatus(USART1, USART_FLAG_ORE) != RESET) {
        (void)USART_ReceiveData(USART1);
    }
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

uint32_t millis(void)
{
    return s_tick_ms;
}

void delay_ms(uint32_t ms)
{
    uint32_t start = s_tick_ms;
    while ((uint32_t)(s_tick_ms - start) < ms) {}
}

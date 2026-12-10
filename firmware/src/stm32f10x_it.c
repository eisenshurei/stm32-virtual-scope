#include "stm32f10x_it.h"

static volatile uint32_t s_tick_ms = 0;

void NMI_Handler(void) {}

void HardFault_Handler(void)
{
    while (1) {}
}

void MemManage_Handler(void)
{
    while (1) {}
}

void BusFault_Handler(void)
{
    while (1) {}
}

void UsageFault_Handler(void)
{
    while (1) {}
}

void SVC_Handler(void) {}
void DebugMon_Handler(void) {}
void PendSV_Handler(void) {}

void SysTick_Handler(void)
{
    s_tick_ms++;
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

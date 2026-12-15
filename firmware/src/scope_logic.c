#include <string.h>
#include "scope_logic.h"
#include "scope_capture.h"
#include "scope_protocol.h"
#include "oled_i2c.h"
#include "w25q64_spi.h"
#include "stm32f10x.h"
#include "task.h"

extern uint8_t *scope_shared_ring_u8(void);

static uint32_t s_logic_rate_hz = 500000u;
static volatile uint8_t s_exti_armed = 0u;
static volatile uint16_t s_logic_trig_idx = 0u;
static SemaphoreHandle_t s_logic_post_sem = NULL;

static void usart3_demo_init(void)
{
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_USART3, ENABLE);

    GPIO_InitTypeDef gpio;
    gpio.GPIO_Pin = GPIO_Pin_10;
    gpio.GPIO_Mode = GPIO_Mode_AF_PP;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOB, &gpio);

    USART_InitTypeDef u;
    u.USART_BaudRate = 115200u;
    u.USART_WordLength = USART_WordLength_8b;
    u.USART_StopBits = USART_StopBits_1;
    u.USART_Parity = USART_Parity_No;
    u.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    u.USART_Mode = USART_Mode_Tx;
    USART_Init(USART3, &u);
    USART_Cmd(USART3, ENABLE);
}

static void configure_passive_inputs(void)
{
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB | RCC_APB2Periph_AFIO, ENABLE);

    GPIO_InitTypeDef gpio;
    gpio.GPIO_Pin = GPIO_Pin_8 | GPIO_Pin_9 | GPIO_Pin_10 | GPIO_Pin_11
                  | GPIO_Pin_12 | GPIO_Pin_13 | GPIO_Pin_14 | GPIO_Pin_15;
    gpio.GPIO_Mode = GPIO_Mode_IPU;
    GPIO_Init(GPIOB, &gpio);
}

static void configure_demo_pins(void)
{
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);

    /* CH3 (PB11): idle pull-up input */
    GPIO_InitTypeDef gpio;
    gpio.GPIO_Pin = GPIO_Pin_11;
    gpio.GPIO_Mode = GPIO_Mode_IPU;
    GPIO_Init(GPIOB, &gpio);

    /* CH0/CH1 (PB8/PB9): I2C OLED; CH2 (PB10): USART3 TX; CH4..CH7 (PB12..PB15): SPI2 W25Q64 */
    oled_bus_prepare();
    usart3_demo_init();
    w25q64_spi_init();
}

uint32_t scope_logic_set_rate(uint32_t sample_rate_hz)
{
    if (sample_rate_hz < SCOPE_LOGIC_MIN_RATE) {
        sample_rate_hz = SCOPE_LOGIC_MIN_RATE;
    }
    if (sample_rate_hz > SCOPE_LOGIC_MAX_RATE) {
        sample_rate_hz = SCOPE_LOGIC_MAX_RATE;
    }

    const uint32_t tim_clk = 72000000u;
    uint32_t total_ticks = tim_clk / sample_rate_hz;
    if (total_ticks < 2u) {
        total_ticks = 2u;
    }

    uint32_t psc = 1u;
    uint32_t arr = total_ticks;
    while (arr > 65536u) {
        psc++;
        arr = total_ticks / psc;
    }
    if (arr < 2u) {
        arr = 2u;
    }

    TIM_Cmd(TIM2, DISABLE);
    TIM_DMACmd(TIM2, TIM_DMA_Update, DISABLE);

    TIM_TimeBaseInitTypeDef tb;
    TIM_TimeBaseStructInit(&tb);
    tb.TIM_Prescaler = (uint16_t)(psc - 1u);
    tb.TIM_CounterMode = TIM_CounterMode_Up;
    tb.TIM_Period = (uint16_t)(arr - 1u);
    tb.TIM_ClockDivision = TIM_CKD_DIV1;
    TIM_TimeBaseInit(TIM2, &tb);

    TIM_SetCounter(TIM2, 0);
    TIM_GenerateEvent(TIM2, TIM_EventSource_Update);
    TIM_ClearFlag(TIM2, TIM_FLAG_Update);

    s_logic_rate_hz = tim_clk / (psc * arr);
    return s_logic_rate_hz;
}

uint32_t scope_logic_get_rate(void)
{
    return s_logic_rate_hz;
}

void scope_logic_init(uint32_t sample_rate_hz)
{
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB | RCC_APB2Periph_AFIO, ENABLE);
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM2, ENABLE);
    RCC_AHBPeriphClockCmd(RCC_AHBPeriph_DMA1, ENABLE);

    configure_demo_pins();
    s_logic_rate_hz = sample_rate_hz;

    NVIC_InitTypeDef nvic;
    nvic.NVIC_IRQChannelPreemptionPriority = 6;
    nvic.NVIC_IRQChannelSubPriority = 0;
    nvic.NVIC_IRQChannelCmd = ENABLE;

    nvic.NVIC_IRQChannel = DMA1_Channel2_IRQn;
    NVIC_Init(&nvic);

    nvic.NVIC_IRQChannel = EXTI9_5_IRQn;
    NVIC_Init(&nvic);
}

void scope_logic_exti8_isr(void)
{
    if (EXTI_GetITStatus(EXTI_Line8) != RESET) {
        EXTI_ClearITPendingBit(EXTI_Line8);
        if (s_exti_armed) {
            s_exti_armed = 0u;
            /* Disable EXTI8 immediately */
            EXTI->IMR &= ~EXTI_Line8;

            uint16_t rem = (uint16_t)DMA_GetCurrDataCounter(DMA1_Channel2);
            s_logic_trig_idx = (uint16_t)((SCOPE_LOGIC_SAMPLES - rem - 1u) & (SCOPE_LOGIC_SAMPLES - 1u));

            uint32_t post = SCOPE_LOGIC_SAMPLES - SCOPE_LOGIC_PRE_SAMPLES;
            scope_post_timer_start(s_logic_rate_hz, post, 1u, s_logic_post_sem);
        }
    }
}

static void delay_short_us(uint32_t us)
{
    for (volatile uint32_t i = 0; i < us * 9u; i++) {
        __NOP();
    }
}

int scope_logic_capture_block(uint8_t *buf, uint16_t count, int emit_demo_bus, SemaphoreHandle_t done_sem)
{
    if (emit_demo_bus) {
        configure_demo_pins();
    } else {
        configure_passive_inputs();
    }

    scope_logic_set_rate(s_logic_rate_hz);
    DMA_Cmd(DMA1_Channel1, DISABLE);
    DMA_Cmd(DMA1_Channel2, DISABLE);
    DMA_ITConfig(DMA1_Channel2, DMA_IT_TC, DISABLE);
    DMA_ClearFlag(DMA1_FLAG_GL2);

    (void)xSemaphoreTake(done_sem, 0);

    DMA_InitTypeDef dma;
    DMA_StructInit(&dma);
    dma.DMA_PeripheralBaseAddr = ((uint32_t)&GPIOB->IDR) + 1u;
    dma.DMA_MemoryBaseAddr = (uint32_t)buf;
    dma.DMA_DIR = DMA_DIR_PeripheralSRC;
    dma.DMA_BufferSize = count;
    dma.DMA_PeripheralInc = DMA_PeripheralInc_Disable;
    dma.DMA_MemoryInc = DMA_MemoryInc_Enable;
    dma.DMA_PeripheralDataSize = DMA_PeripheralDataSize_Byte;
    dma.DMA_MemoryDataSize = DMA_MemoryDataSize_Byte;
    dma.DMA_Mode = DMA_Mode_Normal;
    dma.DMA_Priority = DMA_Priority_VeryHigh;
    dma.DMA_M2M = DMA_M2M_Disable;
    DMA_Init(DMA1_Channel2, &dma);

    TIM_ClearFlag(TIM2, TIM_FLAG_Update);
    DMA_ClearITPendingBit(DMA1_IT_TC2);
    DMA_ITConfig(DMA1_Channel2, DMA_IT_TC, ENABLE);
    TIM_DMACmd(TIM2, TIM_DMA_Update, ENABLE);
    DMA_Cmd(DMA1_Channel2, ENABLE);
    TIM_SetCounter(TIM2, 0);
    TIM_Cmd(TIM2, ENABLE);

    if (emit_demo_bus) {
        delay_short_us(80u);

        /* 1) Burst 5 bytes "STM32" on hardware USART3 (CH2/PB10, 115200 bps, ~434 us) */
        static const char msg[] = "STM32";
        for (uint32_t i = 0; i < 5u; i++) {
            while (USART_GetFlagStatus(USART3, USART_FLAG_TXE) == RESET) {}
            USART_SendData(USART3, (uint16_t)msg[i]);
        }
        while (USART_GetFlagStatus(USART3, USART_FLAG_TC) == RESET) {}

        /* 2) Hardware SPI2 JEDEC ID read on W25Q64 (CH4..CH7 / PB12..PB15, ~235 us) */
        delay_short_us(30u);
        (void)w25q64_read_jedec_id();

        /* 3) Real SSD1306 OLED I2C transaction (CH0..CH1 / PB8..PB9, ~800 us) */
        delay_short_us(30u);
        oled_emit_probe_transaction();
    }

    BaseType_t ok = xSemaphoreTake(done_sem, pdMS_TO_TICKS(500));

    TIM_Cmd(TIM2, DISABLE);
    TIM_DMACmd(TIM2, TIM_DMA_Update, DISABLE);
    DMA_ITConfig(DMA1_Channel2, DMA_IT_TC, DISABLE);
    DMA_Cmd(DMA1_Channel2, DISABLE);
    DMA_ClearFlag(DMA1_FLAG_TC2);
    return (ok == pdTRUE) ? 1 : 0;
}

int scope_logic_capture_hw_triggered(uint8_t *out_buf, uint16_t count,
                                     uint8_t edge, uint8_t is_normal_mode,
                                     uint32_t timeout_ms, SemaphoreHandle_t done_sem)
{
    if (count != SCOPE_LOGIC_SAMPLES) {
        return scope_logic_capture_block(out_buf, count, 0, done_sem);
    }

    uint8_t *ring = scope_shared_ring_u8();
    configure_passive_inputs();
    scope_logic_set_rate(s_logic_rate_hz);

    TIM_Cmd(TIM4, DISABLE);
    TIM_ITConfig(TIM4, TIM_IT_Update, DISABLE);
    EXTI->IMR &= ~EXTI_Line8;
    DMA_Cmd(DMA1_Channel1, DISABLE);
    DMA_Cmd(DMA1_Channel2, DISABLE);
    DMA_ITConfig(DMA1_Channel2, DMA_IT_TC, DISABLE);
    DMA_ClearFlag(DMA1_FLAG_GL2);
    (void)xSemaphoreTake(done_sem, 0);

    /* Circular DMA into shared 2 KB ring buffer */
    DMA_InitTypeDef dma;
    DMA_StructInit(&dma);
    dma.DMA_PeripheralBaseAddr = ((uint32_t)&GPIOB->IDR) + 1u;
    dma.DMA_MemoryBaseAddr = (uint32_t)ring;
    dma.DMA_DIR = DMA_DIR_PeripheralSRC;
    dma.DMA_BufferSize = SCOPE_LOGIC_SAMPLES;
    dma.DMA_PeripheralInc = DMA_PeripheralInc_Disable;
    dma.DMA_MemoryInc = DMA_MemoryInc_Enable;
    dma.DMA_PeripheralDataSize = DMA_PeripheralDataSize_Byte;
    dma.DMA_MemoryDataSize = DMA_MemoryDataSize_Byte;
    dma.DMA_Mode = DMA_Mode_Circular;
    dma.DMA_Priority = DMA_Priority_VeryHigh;
    dma.DMA_M2M = DMA_M2M_Disable;
    DMA_Init(DMA1_Channel2, &dma);

    TIM_ClearFlag(TIM2, TIM_FLAG_Update);
    TIM_DMACmd(TIM2, TIM_DMA_Update, ENABLE);
    DMA_Cmd(DMA1_Channel2, ENABLE);
    TIM_SetCounter(TIM2, 0);
    TIM_Cmd(TIM2, ENABLE);

    /* Fill at least 25% pre-trigger history (512 samples) */
    uint32_t pre_wait_ms = (uint32_t)(((uint64_t)SCOPE_LOGIC_PRE_SAMPLES * 1000ULL) / s_logic_rate_hz) + 1u;
    if (pre_wait_ms > 2u) {
        vTaskDelay(pdMS_TO_TICKS(pre_wait_ms));
    } else {
        while ((SCOPE_LOGIC_SAMPLES - DMA_GetCurrDataCounter(DMA1_Channel2)) < SCOPE_LOGIC_PRE_SAMPLES) {
            taskYIELD();
        }
    }

    /* Arm EXTI8 on PB8 (CH0) */
    GPIO_EXTILineConfig(GPIO_PortSourceGPIOB, GPIO_PinSource8);
    EXTI_InitTypeDef exti;
    exti.EXTI_Line = EXTI_Line8;
    exti.EXTI_Mode = EXTI_Mode_Interrupt;
    exti.EXTI_Trigger = (edge == SCOPE_EDGE_FALLING) ? EXTI_Trigger_Falling : EXTI_Trigger_Rising;
    exti.EXTI_LineCmd = ENABLE;
    s_logic_post_sem = done_sem;
    s_exti_armed = 1u;
    EXTI_ClearITPendingBit(EXTI_Line8);
    EXTI_Init(&exti);

    BaseType_t ok = xSemaphoreTake(done_sem, pdMS_TO_TICKS(timeout_ms));

    /* Clean disarm */
    s_exti_armed = 0u;
    EXTI->IMR &= ~EXTI_Line8;
    TIM_ITConfig(TIM4, TIM_IT_Update, DISABLE);
    TIM_Cmd(TIM4, DISABLE);
    TIM_Cmd(TIM2, DISABLE);
    TIM_DMACmd(TIM2, TIM_DMA_Update, DISABLE);
    DMA_Cmd(DMA1_Channel2, DISABLE);

    if (ok != pdTRUE) {
        if (is_normal_mode) {
            return 0;
        }
        uint16_t rem = (uint16_t)DMA_GetCurrDataCounter(DMA1_Channel2);
        uint16_t start = (uint16_t)((SCOPE_LOGIC_SAMPLES - rem) & (SCOPE_LOGIC_SAMPLES - 1u));
        uint16_t first = (uint16_t)(SCOPE_LOGIC_SAMPLES - start);
        memcpy(out_buf, &ring[start], first);
        if (start > 0u) {
            memcpy(&out_buf[first], &ring[0], start);
        }
        return 1;
    }

    uint16_t start = (uint16_t)((s_logic_trig_idx + SCOPE_LOGIC_SAMPLES - SCOPE_LOGIC_PRE_SAMPLES)
                                & (SCOPE_LOGIC_SAMPLES - 1u));
    uint16_t first = (uint16_t)(SCOPE_LOGIC_SAMPLES - start);
    memcpy(out_buf, &ring[start], first);
    if (start > 0u) {
        memcpy(&out_buf[first], &ring[0], start);
    }
    return 1;
}

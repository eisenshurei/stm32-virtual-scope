#include <string.h>
#include "scope_capture.h"
#include "scope_protocol.h"
#include "stm32f10x.h"
#include "task.h"

/* 2 KB circular ring buffer shared by hardware-triggered ADC (1024 x u16) and Logic (2048 x u8) */
static union {
    uint16_t adc[SCOPE_CAPTURE_SAMPLES];
    uint8_t  logic[2048u];
} s_ring;

static uint32_t s_actual_rate_hz = 100000u;

/* Hardware AWD trigger state machine (shared with ADC1_2_IRQHandler) */
enum {
    AWD_IDLE = 0,
    AWD_WAIT_PRE,
    AWD_ARMED,
    AWD_POST_RUNNING
};

static volatile uint8_t  s_awd_state = AWD_IDLE;
static volatile uint8_t  s_awd_edge  = SCOPE_EDGE_RISING;
static volatile uint16_t s_awd_low   = 1968u;
static volatile uint16_t s_awd_high  = 2128u;
static volatile uint16_t s_trig_idx  = 0u;
static volatile uint8_t  s_awd_hit   = 0u;
static SemaphoreHandle_t s_post_sem  = NULL;
static volatile uint8_t  s_post_is_logic = 0u;

/* Expose the byte view of the 2 KB ring buffer for scope_logic.c without doubling RAM */
uint8_t *scope_shared_ring_u8(void)
{
    return s_ring.logic;
}

void scope_test_pwm_init(uint32_t freq_hz)
{
    if (freq_hz < 10u) {
        freq_hz = 10u;
    }
    if (freq_hz > 100000u) {
        freq_hz = 100000u;
    }

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM3, ENABLE);

    GPIO_InitTypeDef gpio;
    gpio.GPIO_Pin = GPIO_Pin_6;
    gpio.GPIO_Mode = GPIO_Mode_AF_PP;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOA, &gpio);

    uint32_t period = 1000000u / freq_hz;
    if (period < 2u) {
        period = 2u;
    }

    TIM_TimeBaseInitTypeDef tb;
    TIM_TimeBaseStructInit(&tb);
    tb.TIM_Prescaler = 72u - 1u;
    tb.TIM_CounterMode = TIM_CounterMode_Up;
    tb.TIM_Period = (uint16_t)(period - 1u);
    tb.TIM_ClockDivision = TIM_CKD_DIV1;
    TIM_TimeBaseInit(TIM3, &tb);

    TIM_OCInitTypeDef oc;
    TIM_OCStructInit(&oc);
    oc.TIM_OCMode = TIM_OCMode_PWM1;
    oc.TIM_OutputState = TIM_OutputState_Enable;
    oc.TIM_Pulse = (uint16_t)(period / 2u);
    oc.TIM_OCPolarity = TIM_OCPolarity_High;
    TIM_OC1Init(TIM3, &oc);
    TIM_OC1PreloadConfig(TIM3, TIM_OCPreload_Enable);

    TIM_ARRPreloadConfig(TIM3, ENABLE);
    TIM_Cmd(TIM3, ENABLE);
}

static void configure_adc_sample_time(uint32_t sample_rate_hz)
{
    uint8_t st = (sample_rate_hz > 250000u) ? ADC_SampleTime_1Cycles5 : ADC_SampleTime_13Cycles5;
    ADC_RegularChannelConfig(ADC1, ADC_Channel_0, 1, st);
}

void scope_post_timer_start(uint32_t sample_rate_hz, uint32_t post_samples,
                            uint8_t is_logic, SemaphoreHandle_t done_sem)
{
    s_post_sem = done_sem;
    s_post_is_logic = is_logic;

    /* TIM4 runs at 72 MHz; compute exact delay for (post_samples + 4) sample intervals
     * so Circular DMA always completes >= post_samples after trig_idx without wrapping past pre-trigger.
     */
    uint32_t total_us = (uint32_t)(((uint64_t)(post_samples + 4u) * 1000000ULL) / (uint64_t)sample_rate_hz);
    if (total_us < 20u) {
        total_us = 20u;
    }

    uint32_t psc = 72u;   /* 1 MHz tick (1 us resolution) */
    uint32_t arr = total_us;
    while (arr > 65000u) {
        psc *= 2u;
        arr /= 2u;
    }
    if (arr < 2u) {
        arr = 2u;
    }

    TIM_Cmd(TIM4, DISABLE);
    TIM_ITConfig(TIM4, TIM_IT_Update, DISABLE);

    TIM_TimeBaseInitTypeDef tb;
    TIM_TimeBaseStructInit(&tb);
    tb.TIM_Prescaler = (uint16_t)(psc - 1u);
    tb.TIM_CounterMode = TIM_CounterMode_Up;
    tb.TIM_Period = (uint16_t)(arr - 1u);
    tb.TIM_ClockDivision = TIM_CKD_DIV1;
    TIM_TimeBaseInit(TIM4, &tb);

    TIM_SelectOnePulseMode(TIM4, TIM_OPMode_Single);
    TIM_SetCounter(TIM4, 0);
    TIM_GenerateEvent(TIM4, TIM_EventSource_Update);
    TIM_ClearFlag(TIM4, TIM_FLAG_Update);
    TIM_ClearITPendingBit(TIM4, TIM_IT_Update);
    TIM_ITConfig(TIM4, TIM_IT_Update, ENABLE);
    TIM_Cmd(TIM4, ENABLE);
}

void scope_tim4_post_isr(void)
{
    BaseType_t woken = pdFALSE;
    if (TIM_GetITStatus(TIM4, TIM_IT_Update) != RESET) {
        TIM_ClearITPendingBit(TIM4, TIM_IT_Update);
        TIM_ITConfig(TIM4, TIM_IT_Update, DISABLE);
        TIM_Cmd(TIM4, DISABLE);

        /* Freeze capture immediately */
        TIM_Cmd(TIM2, DISABLE);
        if (s_post_is_logic) {
            TIM_DMACmd(TIM2, TIM_DMA_Update, DISABLE);
            DMA_Cmd(DMA1_Channel2, DISABLE);
        } else {
            DMA_Cmd(DMA1_Channel1, DISABLE);
        }

        if (s_post_sem != NULL) {
            xSemaphoreGiveFromISR(s_post_sem, &woken);
        }
    }
    portYIELD_FROM_ISR(woken);
}

void scope_adc_awd_isr(void)
{
    if (ADC_GetITStatus(ADC1, ADC_IT_AWD) != RESET) {
        ADC_ClearITPendingBit(ADC1, ADC_IT_AWD);

        if (s_awd_state == AWD_WAIT_PRE) {
            /* Signal has reached the pre-edge side; now arm the real crossing threshold */
            s_awd_state = AWD_ARMED;
            if (s_awd_edge == SCOPE_EDGE_RISING) {
                ADC_AnalogWatchdogThresholdsConfig(ADC1, s_awd_high, 0u);
            } else {
                ADC_AnalogWatchdogThresholdsConfig(ADC1, 4095u, s_awd_low);
            }
            ADC_ClearITPendingBit(ADC1, ADC_IT_AWD);
        } else if (s_awd_state == AWD_ARMED) {
            /* Hardware edge detected! Latch circular ring write index and schedule 75% post-trigger stop */
            ADC_ITConfig(ADC1, ADC_IT_AWD, DISABLE);
            ADC_AnalogWatchdogCmd(ADC1, ADC_AnalogWatchdog_None);
            s_awd_state = AWD_POST_RUNNING;
            s_awd_hit = 1u;

            uint16_t rem = (uint16_t)DMA_GetCurrDataCounter(DMA1_Channel1);
            s_trig_idx = (uint16_t)((SCOPE_CAPTURE_SAMPLES - rem - 1u) & (SCOPE_CAPTURE_SAMPLES - 1u));

            uint32_t post = SCOPE_CAPTURE_SAMPLES - SCOPE_CAPTURE_PRE_SAMPLES;
            scope_post_timer_start(s_actual_rate_hz, post, 0u, s_post_sem);
        }
    }
}

uint32_t scope_capture_set_rate(uint32_t sample_rate_hz)
{
    if (sample_rate_hz < SCOPE_MIN_SAMPLE_RATE) {
        sample_rate_hz = SCOPE_MIN_SAMPLE_RATE;
    }
    if (sample_rate_hz > SCOPE_MAX_SAMPLE_RATE) {
        sample_rate_hz = SCOPE_MAX_SAMPLE_RATE;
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

    TIM_TimeBaseInitTypeDef tb;
    TIM_TimeBaseStructInit(&tb);
    tb.TIM_Prescaler = (uint16_t)(psc - 1u);
    tb.TIM_CounterMode = TIM_CounterMode_Up;
    tb.TIM_Period = (uint16_t)(arr - 1u);
    tb.TIM_ClockDivision = TIM_CKD_DIV1;
    TIM_TimeBaseInit(TIM2, &tb);

    TIM_OCInitTypeDef oc;
    TIM_OCStructInit(&oc);
    oc.TIM_OCMode = TIM_OCMode_PWM1;
    oc.TIM_OutputState = TIM_OutputState_Enable;
    oc.TIM_Pulse = (uint16_t)(arr / 2u);
    oc.TIM_OCPolarity = TIM_OCPolarity_Low;
    TIM_OC2Init(TIM2, &oc);

    TIM_SetCounter(TIM2, 0);
    TIM_GenerateEvent(TIM2, TIM_EventSource_Update);

    s_actual_rate_hz = tim_clk / (psc * arr);
    configure_adc_sample_time(s_actual_rate_hz);
    return s_actual_rate_hz;
}

uint32_t scope_capture_get_rate(void)
{
    return s_actual_rate_hz;
}

uint16_t scope_measure_vdda_mv(void)
{
    /* Must be called while TIM2/ADC DMA capture is idle */
    TIM_Cmd(TIM2, DISABLE);
    ADC_AnalogWatchdogCmd(ADC1, ADC_AnalogWatchdog_None);

    /* Save CR2, disable DMA, and switch EXTSEL to SWSTART (0b111) with EXTTRIG=1 */
    uint32_t saved_cr2 = ADC1->CR2;
    ADC_DMACmd(ADC1, DISABLE);
    ADC1->CR2 = (ADC1->CR2 & ~(0x07u << 17)) | ADC_ExternalTrigConv_None | (1u << 20);

    ADC_TempSensorVrefintCmd(ENABLE);
    ADC_RegularChannelConfig(ADC1, ADC_Channel_17, 1, ADC_SampleTime_239Cycles5);

    uint32_t sum = 0;
    for (int i = 0; i < 18; i++) {
        ADC_ClearFlag(ADC1, ADC_FLAG_EOC);
        ADC_SoftwareStartConvCmd(ADC1, ENABLE);
        while (ADC_GetFlagStatus(ADC1, ADC_FLAG_EOC) == RESET) {}
        uint16_t sample = ADC_GetConversionValue(ADC1);
        if (i >= 2) {
            sum += sample;
        }
    }

    /* Restore normal CH0 + TIM2_CC2 + DMA configuration */
    ADC1->CR2 = saved_cr2;
    configure_adc_sample_time(s_actual_rate_hz);

    uint32_t avg = sum / 16u;
    if (avg < 800u || avg > 2400u) {
        return 3300u; /* sanity fallback */
    }
    return (uint16_t)((1200u * 4095u + avg / 2u) / avg);
}

void scope_capture_init(uint32_t sample_rate_hz)
{
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_ADC1, ENABLE);
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM2 | RCC_APB1Periph_TIM4, ENABLE);
    RCC_AHBPeriphClockCmd(RCC_AHBPeriph_DMA1, ENABLE);

    RCC_ADCCLKConfig(RCC_PCLK2_Div6);

    GPIO_InitTypeDef gpio;
    gpio.GPIO_Pin = GPIO_Pin_0;
    gpio.GPIO_Mode = GPIO_Mode_AIN;
    GPIO_Init(GPIOA, &gpio);

    ADC_DeInit(ADC1);
    ADC_InitTypeDef adc;
    ADC_StructInit(&adc);
    adc.ADC_Mode = ADC_Mode_Independent;
    adc.ADC_ScanConvMode = DISABLE;
    adc.ADC_ContinuousConvMode = DISABLE;
    adc.ADC_ExternalTrigConv = ADC_ExternalTrigConv_T2_CC2;
    adc.ADC_DataAlign = ADC_DataAlign_Right;
    adc.ADC_NbrOfChannel = 1;
    ADC_Init(ADC1, &adc);

    configure_adc_sample_time(sample_rate_hz);
    ADC_DMACmd(ADC1, ENABLE);
    ADC_Cmd(ADC1, ENABLE);

    ADC_ResetCalibration(ADC1);
    while (ADC_GetResetCalibrationStatus(ADC1) != RESET) {}
    ADC_StartCalibration(ADC1);
    while (ADC_GetCalibrationStatus(ADC1) != RESET) {}

    ADC_ExternalTrigConvCmd(ADC1, ENABLE);

    /* Enable DMA1_Channel1, ADC1_2 (AWD), and TIM4 (post-trigger) IRQs at priority 6 */
    NVIC_InitTypeDef nvic;
    nvic.NVIC_IRQChannelPreemptionPriority = 6;
    nvic.NVIC_IRQChannelSubPriority = 0;
    nvic.NVIC_IRQChannelCmd = ENABLE;

    nvic.NVIC_IRQChannel = DMA1_Channel1_IRQn;
    NVIC_Init(&nvic);

    nvic.NVIC_IRQChannel = ADC1_2_IRQn;
    NVIC_Init(&nvic);

    nvic.NVIC_IRQChannel = TIM4_IRQn;
    NVIC_Init(&nvic);

    scope_capture_set_rate(sample_rate_hz);
}

int scope_capture_block(uint16_t *buf, uint16_t count, SemaphoreHandle_t done_sem)
{
    TIM_Cmd(TIM2, DISABLE);
    TIM_DMACmd(TIM2, TIM_DMA_Update, DISABLE);
    ADC_ITConfig(ADC1, ADC_IT_AWD, DISABLE);
    ADC_AnalogWatchdogCmd(ADC1, ADC_AnalogWatchdog_None);
    DMA_Cmd(DMA1_Channel1, DISABLE);
    DMA_ITConfig(DMA1_Channel1, DMA_IT_TC, DISABLE);
    DMA_ClearFlag(DMA1_FLAG_GL1);

    (void)xSemaphoreTake(done_sem, 0);

    DMA_InitTypeDef dma;
    DMA_StructInit(&dma);
    dma.DMA_PeripheralBaseAddr = (uint32_t)&ADC1->DR;
    dma.DMA_MemoryBaseAddr = (uint32_t)buf;
    dma.DMA_DIR = DMA_DIR_PeripheralSRC;
    dma.DMA_BufferSize = count;
    dma.DMA_PeripheralInc = DMA_PeripheralInc_Disable;
    dma.DMA_MemoryInc = DMA_MemoryInc_Enable;
    dma.DMA_PeripheralDataSize = DMA_PeripheralDataSize_HalfWord;
    dma.DMA_MemoryDataSize = DMA_MemoryDataSize_HalfWord;
    dma.DMA_Mode = DMA_Mode_Normal;
    dma.DMA_Priority = DMA_Priority_High;
    dma.DMA_M2M = DMA_M2M_Disable;
    DMA_Init(DMA1_Channel1, &dma);

    TIM_SetCounter(TIM2, 0);
    TIM_GenerateEvent(TIM2, TIM_EventSource_Update);
    TIM_ClearFlag(TIM2, TIM_FLAG_Update);
    (void)ADC1->DR;
    ADC_ClearFlag(ADC1, ADC_FLAG_EOC | ADC_FLAG_STRT);

    DMA_ClearITPendingBit(DMA1_IT_TC1);
    DMA_ITConfig(DMA1_Channel1, DMA_IT_TC, ENABLE);
    DMA_Cmd(DMA1_Channel1, ENABLE);
    TIM_Cmd(TIM2, ENABLE);

    BaseType_t ok = xSemaphoreTake(done_sem, pdMS_TO_TICKS(500));

    TIM_Cmd(TIM2, DISABLE);
    DMA_ITConfig(DMA1_Channel1, DMA_IT_TC, DISABLE);
    DMA_Cmd(DMA1_Channel1, DISABLE);
    DMA_ClearFlag(DMA1_FLAG_TC1);
    return (ok == pdTRUE) ? 1 : 0;
}

int scope_capture_hw_triggered(uint16_t *out_buf, uint16_t count,
                               uint8_t edge, uint16_t level_raw,
                               uint8_t is_normal_mode, uint32_t timeout_ms,
                               SemaphoreHandle_t done_sem)
{
    if (count != SCOPE_CAPTURE_SAMPLES) {
        return scope_capture_block(out_buf, count, done_sem);
    }

    TIM_Cmd(TIM2, DISABLE);
    TIM_Cmd(TIM4, DISABLE);
    TIM_ITConfig(TIM4, TIM_IT_Update, DISABLE);
    TIM_DMACmd(TIM2, TIM_DMA_Update, DISABLE);
    ADC_ITConfig(ADC1, ADC_IT_AWD, DISABLE);
    ADC_AnalogWatchdogCmd(ADC1, ADC_AnalogWatchdog_None);
    DMA_Cmd(DMA1_Channel1, DISABLE);
    DMA_ITConfig(DMA1_Channel1, DMA_IT_TC, DISABLE);
    DMA_ClearFlag(DMA1_FLAG_GL1);
    (void)xSemaphoreTake(done_sem, 0);

    /* Configure Circular DMA into 2 KB s_ring.adc[1024] */
    DMA_InitTypeDef dma;
    DMA_StructInit(&dma);
    dma.DMA_PeripheralBaseAddr = (uint32_t)&ADC1->DR;
    dma.DMA_MemoryBaseAddr = (uint32_t)s_ring.adc;
    dma.DMA_DIR = DMA_DIR_PeripheralSRC;
    dma.DMA_BufferSize = SCOPE_CAPTURE_SAMPLES;
    dma.DMA_PeripheralInc = DMA_PeripheralInc_Disable;
    dma.DMA_MemoryInc = DMA_MemoryInc_Enable;
    dma.DMA_PeripheralDataSize = DMA_PeripheralDataSize_HalfWord;
    dma.DMA_MemoryDataSize = DMA_MemoryDataSize_HalfWord;
    dma.DMA_Mode = DMA_Mode_Circular;
    dma.DMA_Priority = DMA_Priority_High;
    dma.DMA_M2M = DMA_M2M_Disable;
    DMA_Init(DMA1_Channel1, &dma);

    TIM_SetCounter(TIM2, 0);
    TIM_GenerateEvent(TIM2, TIM_EventSource_Update);
    TIM_ClearFlag(TIM2, TIM_FLAG_Update);
    (void)ADC1->DR;
    ADC_ClearFlag(ADC1, ADC_FLAG_EOC | ADC_FLAG_STRT | ADC_FLAG_AWD);

    DMA_Cmd(DMA1_Channel1, ENABLE);
    TIM_Cmd(TIM2, ENABLE);

    /* Step 1: Fill at least 25% pre-trigger history (256 samples) before arming AWD */
    uint32_t pre_wait_ms = (uint32_t)(((uint64_t)SCOPE_CAPTURE_PRE_SAMPLES * 1000ULL) / s_actual_rate_hz) + 1u;
    if (pre_wait_ms > 2u) {
        vTaskDelay(pdMS_TO_TICKS(pre_wait_ms));
    } else {
        while ((SCOPE_CAPTURE_SAMPLES - DMA_GetCurrDataCounter(DMA1_Channel1)) < SCOPE_CAPTURE_PRE_SAMPLES) {
            taskYIELD();
        }
    }

    /* Step 2: Arm two-stage hardware Analog Watchdog with ±80 LSB (~64 mV) hysteresis */
    const uint16_t hyst = 80u;
    if (level_raw > 4095u) {
        level_raw = 4095u;
    }
    s_awd_edge = edge;
    s_awd_low  = (level_raw > hyst) ? (uint16_t)(level_raw - hyst) : 0u;
    s_awd_high = ((uint32_t)level_raw + hyst < 4095u) ? (uint16_t)(level_raw + hyst) : 4095u;
    s_awd_hit  = 0u;
    s_post_sem = done_sem;
    s_awd_state = AWD_WAIT_PRE;

    ADC_AnalogWatchdogSingleChannelConfig(ADC1, ADC_Channel_0);
    if (edge == SCOPE_EDGE_RISING) {
        ADC_AnalogWatchdogThresholdsConfig(ADC1, 4095u, s_awd_low);
    } else {
        ADC_AnalogWatchdogThresholdsConfig(ADC1, s_awd_high, 0u);
    }
    ADC_ClearITPendingBit(ADC1, ADC_IT_AWD);
    ADC_AnalogWatchdogCmd(ADC1, ADC_AnalogWatchdog_SingleRegEnable);
    ADC_ITConfig(ADC1, ADC_IT_AWD, ENABLE);

    /* Step 3: Wait for TIM4 post-trigger completion semaphore (or timeout) */
    BaseType_t ok = xSemaphoreTake(done_sem, pdMS_TO_TICKS(timeout_ms));

    /* Cleanly disarm hardware */
    ADC_ITConfig(ADC1, ADC_IT_AWD, DISABLE);
    ADC_AnalogWatchdogCmd(ADC1, ADC_AnalogWatchdog_None);
    TIM_ITConfig(TIM4, TIM_IT_Update, DISABLE);
    TIM_Cmd(TIM4, DISABLE);
    TIM_Cmd(TIM2, DISABLE);
    DMA_Cmd(DMA1_Channel1, DISABLE);
    s_awd_state = AWD_IDLE;

    if (ok != pdTRUE) {
        if (is_normal_mode) {
            return 0; /* Normal mode: do not emit untriggered frames */
        }
        /* Auto mode fallback: unwrap latest rolling 1024 samples */
        uint16_t rem = (uint16_t)DMA_GetCurrDataCounter(DMA1_Channel1);
        uint16_t start = (uint16_t)((SCOPE_CAPTURE_SAMPLES - rem) & (SCOPE_CAPTURE_SAMPLES - 1u));
        uint16_t first = (uint16_t)(SCOPE_CAPTURE_SAMPLES - start);
        memcpy(out_buf, &s_ring.adc[start], first * sizeof(uint16_t));
        if (start > 0u) {
            memcpy(&out_buf[first], &s_ring.adc[0], start * sizeof(uint16_t));
        }
        return 1;
    }

    /* Hardware trigger succeeded: unwrap so trig_idx lands at out_buf[SCOPE_CAPTURE_PRE_SAMPLES] (25%) */
    uint16_t start = (uint16_t)((s_trig_idx + SCOPE_CAPTURE_SAMPLES - SCOPE_CAPTURE_PRE_SAMPLES)
                                & (SCOPE_CAPTURE_SAMPLES - 1u));
    uint16_t first = (uint16_t)(SCOPE_CAPTURE_SAMPLES - start);
    memcpy(out_buf, &s_ring.adc[start], first * sizeof(uint16_t));
    if (start > 0u) {
        memcpy(&out_buf[first], &s_ring.adc[0], start * sizeof(uint16_t));
    }
    return 1;
}

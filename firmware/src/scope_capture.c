#include "scope_capture.h"
#include "stm32f10x.h"

static uint32_t s_actual_rate_hz = 100000u;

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

    /* PA6: TIM3_CH1 alternate-function push-pull */
    GPIO_InitTypeDef gpio;
    gpio.GPIO_Pin = GPIO_Pin_6;
    gpio.GPIO_Mode = GPIO_Mode_AF_PP;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOA, &gpio);

    /* 72 MHz / 72 = 1 MHz timer tick */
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
    /* ADCCLK = 12 MHz.
     * At <= 250 kSps use 13.5 cycles (total 26 cycles = 2.17 us, better input impedance tolerance).
     * Above 250 kSps use 1.5 cycles (total 14 cycles = 1.17 us, supports up to 857 kSps).
     */
    uint8_t st = (sample_rate_hz > 250000u) ? ADC_SampleTime_1Cycles5 : ADC_SampleTime_13Cycles5;
    ADC_RegularChannelConfig(ADC1, ADC_Channel_0, 1, st);
}

uint32_t scope_capture_set_rate(uint32_t sample_rate_hz)
{
    if (sample_rate_hz < SCOPE_MIN_SAMPLE_RATE) {
        sample_rate_hz = SCOPE_MIN_SAMPLE_RATE;
    }
    if (sample_rate_hz > SCOPE_MAX_SAMPLE_RATE) {
        sample_rate_hz = SCOPE_MAX_SAMPLE_RATE;
    }

    /* TIM2 clock is 72 MHz (APB1 prescaler=2 -> timer clock = 2 * 36 MHz = 72 MHz) */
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
    /* PWM1 with OutputState=Enable generates internal T2_CC2 rising edge once per period
     * without requiring PA1 to be configured as AF output.
     */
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

void scope_capture_init(uint32_t sample_rate_hz)
{
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_ADC1, ENABLE);
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM2, ENABLE);
    RCC_AHBPeriphClockCmd(RCC_AHBPeriph_DMA1, ENABLE);

    /* ADCCLK = PCLK2 / 6 = 72 MHz / 6 = 12 MHz (max allowed is 14 MHz) */
    RCC_ADCCLKConfig(RCC_PCLK2_Div6);

    /* PA0: ADC1_IN0 analog input */
    GPIO_InitTypeDef gpio;
    gpio.GPIO_Pin = GPIO_Pin_0;
    gpio.GPIO_Mode = GPIO_Mode_AIN;
    GPIO_Init(GPIOA, &gpio);

    /* ADC1: single channel, external trigger on TIM2_CC2 */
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

    /* Power-up calibration */
    ADC_ResetCalibration(ADC1);
    while (ADC_GetResetCalibrationStatus(ADC1) != RESET) {}
    ADC_StartCalibration(ADC1);
    while (ADC_GetCalibrationStatus(ADC1) != RESET) {}

    ADC_ExternalTrigConvCmd(ADC1, ENABLE);

    /* Enable DMA1_Channel1 IRQ at priority 6 (>= configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY) */
    NVIC_InitTypeDef nvic;
    nvic.NVIC_IRQChannel = DMA1_Channel1_IRQn;
    nvic.NVIC_IRQChannelPreemptionPriority = 6;
    nvic.NVIC_IRQChannelSubPriority = 0;
    nvic.NVIC_IRQChannelCmd = ENABLE;
    NVIC_Init(&nvic);

    scope_capture_set_rate(sample_rate_hz);
}

int scope_capture_block(uint16_t *buf, uint16_t count, SemaphoreHandle_t done_sem)
{
    TIM_Cmd(TIM2, DISABLE);
    TIM_DMACmd(TIM2, TIM_DMA_Update, DISABLE);
    DMA_Cmd(DMA1_Channel1, DISABLE);
    DMA_ITConfig(DMA1_Channel1, DMA_IT_TC, DISABLE);
    DMA_ClearFlag(DMA1_FLAG_GL1);

    /* Drain any stale semaphore token before arming DMA */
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

    /* Clear any stale EOC/STRT flags and reset TIM2 comparator cleanly before arming DMA */
    TIM_SetCounter(TIM2, 0);
    TIM_GenerateEvent(TIM2, TIM_EventSource_Update);
    TIM_ClearFlag(TIM2, TIM_FLAG_Update);
    (void)ADC1->DR;
    ADC_ClearFlag(ADC1, ADC_FLAG_EOC | ADC_FLAG_STRT);

    DMA_ClearITPendingBit(DMA1_IT_TC1);
    DMA_ITConfig(DMA1_Channel1, DMA_IT_TC, ENABLE);
    DMA_Cmd(DMA1_Channel1, ENABLE);
    TIM_Cmd(TIM2, ENABLE);

    /* Yield CPU until DMA1_Channel1_IRQHandler signals completion (max 500 ms safety timeout) */
    BaseType_t ok = xSemaphoreTake(done_sem, pdMS_TO_TICKS(500));

    TIM_Cmd(TIM2, DISABLE);
    DMA_ITConfig(DMA1_Channel1, DMA_IT_TC, DISABLE);
    DMA_Cmd(DMA1_Channel1, DISABLE);
    DMA_ClearFlag(DMA1_FLAG_TC1);
    return (ok == pdTRUE) ? 1 : 0;
}

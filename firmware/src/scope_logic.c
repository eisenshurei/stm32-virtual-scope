#include "scope_logic.h"
#include "oled_i2c.h"
#include "stm32f10x.h"

static uint32_t s_logic_rate_hz = 500000u;

static void usart3_demo_init(void)
{
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_USART3, ENABLE);

    /* PB10 = USART3_TX (CH2 on logic analyzer) */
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
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);

    GPIO_InitTypeDef gpio;
    gpio.GPIO_Pin = GPIO_Pin_8 | GPIO_Pin_9 | GPIO_Pin_10 | GPIO_Pin_11
                  | GPIO_Pin_12 | GPIO_Pin_13 | GPIO_Pin_14 | GPIO_Pin_15;
    gpio.GPIO_Mode = GPIO_Mode_IPU;
    GPIO_Init(GPIOB, &gpio);
}

static void configure_demo_pins(void)
{
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);

    /* CH3..CH7 (PB11..PB15): pull-up inputs */
    GPIO_InitTypeDef gpio;
    gpio.GPIO_Pin = GPIO_Pin_11 | GPIO_Pin_12 | GPIO_Pin_13 | GPIO_Pin_14 | GPIO_Pin_15;
    gpio.GPIO_Mode = GPIO_Mode_IPU;
    GPIO_Init(GPIOB, &gpio);

    /* CH0/CH1 (PB8/PB9): I2C bus (Open-Drain if OLED attached, else push-pull) */
    oled_bus_prepare();

    /* CH2 (PB10): hardware USART3 TX @ 115200 bps */
    usart3_demo_init();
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
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM2, ENABLE);
    RCC_AHBPeriphClockCmd(RCC_AHBPeriph_DMA1, ENABLE);

    configure_demo_pins();
    s_logic_rate_hz = sample_rate_hz;

    /* Enable DMA1_Channel2 IRQ at priority 6 (>= configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY) */
    NVIC_InitTypeDef nvic;
    nvic.NVIC_IRQChannel = DMA1_Channel2_IRQn;
    nvic.NVIC_IRQChannelPreemptionPriority = 6;
    nvic.NVIC_IRQChannelSubPriority = 0;
    nvic.NVIC_IRQChannelCmd = ENABLE;
    NVIC_Init(&nvic);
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

    /* Ensure TIM2 is programmed for logic rate and ADC DMA is off */
    scope_logic_set_rate(s_logic_rate_hz);
    DMA_Cmd(DMA1_Channel1, DISABLE);
    DMA_Cmd(DMA1_Channel2, DISABLE);
    DMA_ITConfig(DMA1_Channel2, DMA_IT_TC, DISABLE);
    DMA_ClearFlag(DMA1_FLAG_GL2);

    (void)xSemaphoreTake(done_sem, 0);

    /* DMA1_Channel2 is triggered by TIM2_UP; read high byte of GPIOB->IDR (PB8..PB15) */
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
        /* Lead-in idle high time (~120 us) so START edges sit cleanly inside the capture */
        delay_short_us(120u);

        /* Burst 5 bytes "STM32" on hardware USART3 (PB10, 115200 bps, ~434 us total) */
        static const char msg[] = "STM32";
        for (uint32_t i = 0; i < 5u; i++) {
            while (USART_GetFlagStatus(USART3, USART_FLAG_TXE) == RESET) {}
            USART_SendData(USART3, (uint16_t)msg[i]);
        }
        while (USART_GetFlagStatus(USART3, USART_FLAG_TC) == RESET) {}

        /* Emit a real SSD1306 I2C command transaction on PB8/PB9 (~800 us) */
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

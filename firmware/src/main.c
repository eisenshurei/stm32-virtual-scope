#include "stm32f10x.h"
#include "stm32f10x_it.h"
#include "scope_capture.h"
#include "scope_protocol.h"

/*
 * Stage 1/W2 Oscilloscope Firmware for STM32F103C8T6:
 * - PA6 (TIM3_CH1): 1 kHz 50% duty square wave self-test output (0..3.3 V)
 * - PA0 (ADC1_IN0): 12-bit analog capture triggered by TIM2_CC2 -> DMA1_Channel1
 * - PA9/PA10 (USART1 @ 115200): binary frame TX (docs/protocol.md) + command RX
 * - PC13: status LED (toggles after each transmitted waveform frame)
 */

static uint16_t s_adc_buf[SCOPE_CAPTURE_SAMPLES];

static void led_init(void)
{
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOC, ENABLE);

    GPIO_InitTypeDef gpio;
    gpio.GPIO_Pin = GPIO_Pin_13;
    gpio.GPIO_Mode = GPIO_Mode_Out_PP;
    gpio.GPIO_Speed = GPIO_Speed_2MHz;
    GPIO_Init(GPIOC, &gpio);

    GPIO_SetBits(GPIOC, GPIO_Pin_13); /* active-low LED off */
}

static void led_toggle(void)
{
    if (GPIO_ReadOutputDataBit(GPIOC, GPIO_Pin_13) == Bit_SET) {
        GPIO_ResetBits(GPIOC, GPIO_Pin_13);
    } else {
        GPIO_SetBits(GPIOC, GPIO_Pin_13);
    }
}

static void usart1_init(uint32_t baudrate)
{
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_USART1, ENABLE);

    GPIO_InitTypeDef gpio;
    gpio.GPIO_Pin = GPIO_Pin_9;
    gpio.GPIO_Mode = GPIO_Mode_AF_PP;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOA, &gpio);

    gpio.GPIO_Pin = GPIO_Pin_10;
    gpio.GPIO_Mode = GPIO_Mode_IN_FLOATING;
    GPIO_Init(GPIOA, &gpio);

    USART_InitTypeDef usart;
    usart.USART_BaudRate = baudrate;
    usart.USART_WordLength = USART_WordLength_8b;
    usart.USART_StopBits = USART_StopBits_1;
    usart.USART_Parity = USART_Parity_No;
    usart.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    usart.USART_Mode = USART_Mode_Tx | USART_Mode_Rx;
    USART_Init(USART1, &usart);

    USART_ITConfig(USART1, USART_IT_RXNE, ENABLE);

    NVIC_InitTypeDef nvic;
    nvic.NVIC_IRQChannel = USART1_IRQn;
    nvic.NVIC_IRQChannelPreemptionPriority = 1;
    nvic.NVIC_IRQChannelSubPriority = 0;
    nvic.NVIC_IRQChannelCmd = ENABLE;
    NVIC_Init(&nvic);

    USART_Cmd(USART1, ENABLE);
}

static void usart1_send_byte(uint8_t b)
{
    while (USART_GetFlagStatus(USART1, USART_FLAG_TXE) == RESET) {}
    USART_SendData(USART1, b);
}

static void send_analog_frame(uint8_t seq, uint32_t sample_rate_hz, const uint16_t *samples, uint16_t count)
{
    uint8_t hdr[8];
    hdr[0] = SCOPE_FRAME_ANALOG;
    hdr[1] = seq;
    hdr[2] = (uint8_t)(sample_rate_hz & 0xFFu);
    hdr[3] = (uint8_t)((sample_rate_hz >> 8) & 0xFFu);
    hdr[4] = (uint8_t)((sample_rate_hz >> 16) & 0xFFu);
    hdr[5] = (uint8_t)((sample_rate_hz >> 24) & 0xFFu);
    hdr[6] = (uint8_t)(count & 0xFFu);
    hdr[7] = (uint8_t)((count >> 8) & 0xFFu);

    uint16_t crc = scope_crc16_buffer(hdr, sizeof(hdr));

    /* SOF */
    usart1_send_byte(SCOPE_SOF_TX_0);
    usart1_send_byte(SCOPE_SOF_TX_1);

    /* Header */
    for (uint32_t i = 0; i < sizeof(hdr); i++) {
        usart1_send_byte(hdr[i]);
    }

    /* Payload (little-endian uint16 samples) */
    for (uint16_t i = 0; i < count; i++) {
        uint8_t lo = (uint8_t)(samples[i] & 0xFFu);
        uint8_t hi = (uint8_t)((samples[i] >> 8) & 0xFFu);
        crc = scope_crc16_update(crc, lo);
        crc = scope_crc16_update(crc, hi);
        usart1_send_byte(lo);
        usart1_send_byte(hi);
    }

    /* CRC16 (little-endian) */
    usart1_send_byte((uint8_t)(crc & 0xFFu));
    usart1_send_byte((uint8_t)((crc >> 8) & 0xFFu));
}

int main(void)
{
    NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);
    SysTick_Config(SystemCoreClock / 1000u);

    led_init();
    usart1_init(115200u);
    scope_test_pwm_init(1000u);       /* PA6 = 1 kHz 50% square wave */
    scope_capture_init(100000u);      /* PA0 = ADC1 @ 100 kSps */

    scope_cmd_parser_t parser;
    scope_cmd_parser_init(&parser);

    uint8_t seq = 0;
    uint8_t continuous = 1;           /* Stream immediately after boot */
    uint8_t single_req = 0;

    while (1) {
        /* Drain any pending host commands */
        uint8_t rx_byte;
        scope_cmd_t cmd;
        while (usart1_rx_pop(&rx_byte)) {
            if (scope_cmd_parser_feed(&parser, rx_byte, &cmd)) {
                switch (cmd.cmd) {
                case SCOPE_CMD_SET_RATE:
                    if (cmd.len == 4u) {
                        uint32_t rate = (uint32_t)cmd.arg[0]
                                      | ((uint32_t)cmd.arg[1] << 8)
                                      | ((uint32_t)cmd.arg[2] << 16)
                                      | ((uint32_t)cmd.arg[3] << 24);
                        scope_capture_set_rate(rate);
                    }
                    break;
                case SCOPE_CMD_SINGLE:
                    continuous = 0;
                    single_req = 1;
                    break;
                case SCOPE_CMD_START_CONT:
                    continuous = 1;
                    single_req = 0;
                    break;
                case SCOPE_CMD_STOP:
                    continuous = 0;
                    single_req = 0;
                    break;
                default:
                    break;
                }
            }
        }

        if (continuous || single_req) {
            single_req = 0;
            scope_capture_block(s_adc_buf, SCOPE_CAPTURE_SAMPLES);
            send_analog_frame(seq++, scope_capture_get_rate(), s_adc_buf, SCOPE_CAPTURE_SAMPLES);
            led_toggle();
        }
    }
}

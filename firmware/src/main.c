#include "stm32f10x.h"
#include "stm32f10x_it.h"
#include "scope_capture.h"
#include "scope_logic.h"
#include "scope_protocol.h"
#include "oled_i2c.h"

/*
 * v0.2 Dual-Mode Virtual Instrument Firmware for STM32F103C8T6:
 * - Mode 0 (Oscilloscope): TIM2_CC2 -> ADC1 (PA0) + DMA1_Ch1 (1024 x 12-bit, 10k-500kSps)
 *   plus TIM3_CH1 (PA6) 1 kHz 50% duty self-test PWM.
 * - Mode 1 (8-CH Logic Passive): TIM2_UP -> DMA1_Ch2 reads GPIOB->IDR[15:8] (PB8..PB15, 2048 B)
 * - Mode 2 (8-CH Logic + Bus Demo): Captures PB8..PB15 while emitting real hardware USART3
 *   "STM32" on PB10 and real SSD1306 I2C command frame on PB8(SCL)/PB9(SDA).
 * - USART1 (PA9/PA10 @ 921600 bps): binary frame TX + interrupt RX command parser.
 * - Optional 0.96" I2C OLED on PB8/PB9: auto-detected at boot for live status readout.
 */

/* Shared 2048-byte capture buffer: 1024 uint16 samples (ADC) OR 2048 uint8 snapshots (Logic) */
static union {
    uint16_t adc[SCOPE_CAPTURE_SAMPLES];
    uint8_t  logic[SCOPE_LOGIC_SAMPLES];
} s_cap_buf;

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

static void send_frame_header(uint8_t frame_type, uint8_t seq, uint32_t sample_rate_hz,
                              uint16_t count, uint16_t *crc_out)
{
    uint8_t hdr[8];
    hdr[0] = frame_type;
    hdr[1] = seq;
    hdr[2] = (uint8_t)(sample_rate_hz & 0xFFu);
    hdr[3] = (uint8_t)((sample_rate_hz >> 8) & 0xFFu);
    hdr[4] = (uint8_t)((sample_rate_hz >> 16) & 0xFFu);
    hdr[5] = (uint8_t)((sample_rate_hz >> 24) & 0xFFu);
    hdr[6] = (uint8_t)(count & 0xFFu);
    hdr[7] = (uint8_t)((count >> 8) & 0xFFu);

    *crc_out = scope_crc16_buffer(hdr, sizeof(hdr));

    usart1_send_byte(SCOPE_SOF_TX_0);
    usart1_send_byte(SCOPE_SOF_TX_1);
    for (uint32_t i = 0; i < sizeof(hdr); i++) {
        usart1_send_byte(hdr[i]);
    }
}

static void send_analog_frame(uint8_t seq, uint32_t sample_rate_hz, const uint16_t *samples, uint16_t count)
{
    uint16_t crc = 0;
    send_frame_header(SCOPE_FRAME_ANALOG, seq, sample_rate_hz, count, &crc);

    for (uint16_t i = 0; i < count; i++) {
        uint8_t lo = (uint8_t)(samples[i] & 0xFFu);
        uint8_t hi = (uint8_t)((samples[i] >> 8) & 0xFFu);
        crc = scope_crc16_update(crc, lo);
        crc = scope_crc16_update(crc, hi);
        usart1_send_byte(lo);
        usart1_send_byte(hi);
    }

    usart1_send_byte((uint8_t)(crc & 0xFFu));
    usart1_send_byte((uint8_t)((crc >> 8) & 0xFFu));
}

static void send_logic_frame(uint8_t seq, uint32_t sample_rate_hz, const uint8_t *samples, uint16_t count)
{
    uint16_t crc = 0;
    send_frame_header(SCOPE_FRAME_LOGIC, seq, sample_rate_hz, count, &crc);

    for (uint16_t i = 0; i < count; i++) {
        uint8_t b = samples[i];
        crc = scope_crc16_update(crc, b);
        usart1_send_byte(b);
    }

    usart1_send_byte((uint8_t)(crc & 0xFFu));
    usart1_send_byte((uint8_t)((crc >> 8) & 0xFFu));
}

int main(void)
{
    NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);
    SysTick_Config(SystemCoreClock / 1000u);

    led_init();
    usart1_init(921600u);
    (void)oled_init();                /* Auto-detect & greet on 0.96" OLED if connected on PB8/PB9 */
    scope_test_pwm_init(1000u);       /* PA6 = 1 kHz 50% square wave */
    scope_logic_init(500000u);        /* Logic default 500 kSps */
    scope_capture_init(100000u);      /* PA0 = ADC1 @ 100 kSps */

    scope_cmd_parser_t parser;
    scope_cmd_parser_init(&parser);

    uint8_t seq = 0;
    uint8_t mode = SCOPE_MODE_OSC;
    uint8_t continuous = 1;
    uint8_t single_req = 0;

    while (1) {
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
                        if (mode == SCOPE_MODE_OSC) {
                            scope_capture_set_rate(rate);
                        } else {
                            scope_logic_set_rate(rate);
                        }
                    }
                    break;
                case SCOPE_CMD_SET_MODE:
                    if (cmd.len == 1u && cmd.arg[0] <= SCOPE_MODE_LOGIC_DEMO) {
                        mode = cmd.arg[0];
                        if (mode == SCOPE_MODE_OSC) {
                            scope_capture_set_rate(scope_capture_get_rate());
                            oled_draw_line(1u, "MODE: OSC 12-BIT");
                        } else if (mode == SCOPE_MODE_LOGIC) {
                            scope_logic_set_rate(scope_logic_get_rate());
                            oled_draw_line(1u, "MODE: LOGIC 8-CH");
                        } else {
                            scope_logic_set_rate(scope_logic_get_rate());
                            oled_draw_line(1u, "MODE: LOGIC DEMO");
                        }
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
            if (mode == SCOPE_MODE_OSC) {
                scope_capture_block(s_cap_buf.adc, SCOPE_CAPTURE_SAMPLES);
                send_analog_frame(seq++, scope_capture_get_rate(), s_cap_buf.adc, SCOPE_CAPTURE_SAMPLES);
            } else {
                int demo = (mode == SCOPE_MODE_LOGIC_DEMO) ? 1 : 0;
                scope_logic_capture_block(s_cap_buf.logic, SCOPE_LOGIC_SAMPLES, demo);
                send_logic_frame(seq++, scope_logic_get_rate(), s_cap_buf.logic, SCOPE_LOGIC_SAMPLES);
            }
            led_toggle();
        }
    }
}

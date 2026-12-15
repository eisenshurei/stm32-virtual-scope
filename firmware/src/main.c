#include <string.h>
#include "stm32f10x.h"
#include "stm32f10x_it.h"
#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"
#include "semphr.h"
#include "scope_capture.h"
#include "scope_logic.h"
#include "scope_protocol.h"
#include "oled_i2c.h"

/*
 * v1.0 FreeRTOS Dual-Mode Virtual Instrument Firmware for STM32F103C8T6:
 * - CmdTask (prio 3): woken by USART1 RX ISR notification; parses binary host commands,
 *   updates shared config atomically, and notifies OledTask + CaptureTxTask.
 * - CaptureTxTask (prio 2): runs TIM2+DMA1_Ch1 (ADC) or TIM2+DMA1_Ch2 (8-CH Logic) using
 *   DMA TC interrupt + binary semaphore (zero busy-waiting), protects PB8/PB9 with I2C mutex,
 *   and streams CRC-16 binary frames at 921600 bps.
 * - OledTask (prio 1): updates 0.96" SSD1306 OLED (mode, rate, live FreeRTOS heap free)
 *   safely via g_i2c_bus_mutex (skipped in passive logic mode to keep PB8/PB9 high-Z input).
 */

/* Shared 2048-byte DMA capture buffer */
static union {
    uint16_t adc[SCOPE_CAPTURE_SAMPLES];
    uint8_t  logic[SCOPE_LOGIC_SAMPLES];
} s_cap_buf;

typedef struct {
    uint8_t  mode;
    uint32_t osc_rate_hz;
    uint32_t logic_rate_hz;
    uint8_t  continuous;
    uint8_t  single_req;
    uint8_t  hw_dirty;
} scope_state_t;

typedef struct {
    uint8_t  mode;
    uint32_t rate_hz;
} oled_msg_t;

static scope_state_t s_state = {
    .mode          = SCOPE_MODE_OSC,
    .osc_rate_hz   = 100000u,
    .logic_rate_hz = 500000u,
    .continuous    = 1u,
    .single_req    = 0u,
    .hw_dirty      = 1u
};

static SemaphoreHandle_t g_dma_done_sem  = NULL;
static SemaphoreHandle_t g_i2c_bus_mutex = NULL;
static QueueHandle_t     g_oled_queue    = NULL;
static TaskHandle_t      g_cmd_task      = NULL;
static TaskHandle_t      g_cap_task      = NULL;

static void led_init(void)
{
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOC, ENABLE);
    GPIO_InitTypeDef gpio;
    gpio.GPIO_Pin = GPIO_Pin_13;
    gpio.GPIO_Mode = GPIO_Mode_Out_PP;
    gpio.GPIO_Speed = GPIO_Speed_2MHz;
    GPIO_Init(GPIOC, &gpio);
    GPIO_SetBits(GPIOC, GPIO_Pin_13);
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

    /* Priority 6 >= configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY (5) */
    NVIC_InitTypeDef nvic;
    nvic.NVIC_IRQChannel = USART1_IRQn;
    nvic.NVIC_IRQChannelPreemptionPriority = 6;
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

/* Lightweight unsigned integer append to avoid pulling heavy printf into Flash */
static char *append_str(char *dst, const char *src)
{
    while (*src) {
        *dst++ = *src++;
    }
    *dst = '\0';
    return dst;
}

static char *append_u32(char *dst, uint32_t val)
{
    char tmp[12];
    int n = 0;
    if (val == 0u) {
        *dst++ = '0';
        *dst = '\0';
        return dst;
    }
    while (val > 0u && n < (int)sizeof(tmp)) {
        tmp[n++] = (char)('0' + (val % 10u));
        val /= 10u;
    }
    while (n > 0) {
        *dst++ = tmp[--n];
    }
    *dst = '\0';
    return dst;
}

/* ---------------- Task 1: Command Parser (High Priority) ---------------- */
static void vCmdTask(void *arg)
{
    (void)arg;
    scope_cmd_parser_t parser;
    scope_cmd_parser_init(&parser);

    for (;;) {
        /* Block until USART1 RX ISR notifies us (or periodic check every 50 ms) */
        (void)ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(50));

        uint8_t rx_byte;
        scope_cmd_t cmd;
        while (usart1_rx_pop(&rx_byte)) {
            if (scope_cmd_parser_feed(&parser, rx_byte, &cmd)) {
                oled_msg_t msg;
                int notify_oled = 0;
                int wake_cap = 0;

                taskENTER_CRITICAL();
                switch (cmd.cmd) {
                case SCOPE_CMD_SET_RATE:
                    if (cmd.len == 4u) {
                        uint32_t rate = (uint32_t)cmd.arg[0]
                                      | ((uint32_t)cmd.arg[1] << 8)
                                      | ((uint32_t)cmd.arg[2] << 16)
                                      | ((uint32_t)cmd.arg[3] << 24);
                        if (s_state.mode == SCOPE_MODE_OSC) {
                            s_state.osc_rate_hz = rate;
                        } else {
                            s_state.logic_rate_hz = rate;
                        }
                        s_state.hw_dirty = 1u;
                        notify_oled = 1;
                    }
                    break;
                case SCOPE_CMD_SET_MODE:
                    if (cmd.len == 1u && cmd.arg[0] <= SCOPE_MODE_LOGIC_DEMO) {
                        s_state.mode = cmd.arg[0];
                        s_state.hw_dirty = 1u;
                        notify_oled = 1;
                        wake_cap = 1;
                    }
                    break;
                case SCOPE_CMD_SINGLE:
                    s_state.continuous = 0u;
                    s_state.single_req = 1u;
                    wake_cap = 1;
                    break;
                case SCOPE_CMD_START_CONT:
                    s_state.continuous = 1u;
                    s_state.single_req = 0u;
                    wake_cap = 1;
                    break;
                case SCOPE_CMD_STOP:
                    s_state.continuous = 0u;
                    s_state.single_req = 0u;
                    break;
                default:
                    break;
                }
                msg.mode = s_state.mode;
                msg.rate_hz = (s_state.mode == SCOPE_MODE_OSC) ? s_state.osc_rate_hz : s_state.logic_rate_hz;
                taskEXIT_CRITICAL();

                if (notify_oled && g_oled_queue != NULL) {
                    (void)xQueueOverwrite(g_oled_queue, &msg);
                }
                if (wake_cap && g_cap_task != NULL) {
                    xTaskNotifyGive(g_cap_task);
                }
            }
        }
    }
}

/* ---------------- Task 2: Capture & Binary Stream TX (Medium Priority) ---------------- */
static void vCaptureTxTask(void *arg)
{
    (void)arg;
    uint8_t seq = 0;

    for (;;) {
        scope_state_t snap;
        taskENTER_CRITICAL();
        snap = s_state;
        if (s_state.single_req) {
            s_state.single_req = 0u;
        }
        s_state.hw_dirty = 0u;
        taskEXIT_CRITICAL();

        if (!snap.continuous && !snap.single_req) {
            /* Stopped: block cleanly until CmdTask wakes us */
            (void)ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(100));
            continue;
        }

        if (snap.mode == SCOPE_MODE_OSC) {
            if (snap.hw_dirty) {
                scope_capture_set_rate(snap.osc_rate_hz);
            }
            if (scope_capture_block(s_cap_buf.adc, SCOPE_CAPTURE_SAMPLES, g_dma_done_sem)) {
                send_analog_frame(seq++, scope_capture_get_rate(), s_cap_buf.adc, SCOPE_CAPTURE_SAMPLES);
                led_toggle();
            }
        } else {
            int demo = (snap.mode == SCOPE_MODE_LOGIC_DEMO) ? 1 : 0;
            /* Acquire PB8/PB9 I2C bus mutex so OledTask never collides during logic capture */
            if (xSemaphoreTake(g_i2c_bus_mutex, pdMS_TO_TICKS(200)) == pdTRUE) {
                if (snap.hw_dirty) {
                    scope_logic_set_rate(snap.logic_rate_hz);
                }
                int ok = scope_logic_capture_block(s_cap_buf.logic, SCOPE_LOGIC_SAMPLES, demo, g_dma_done_sem);
                xSemaphoreGive(g_i2c_bus_mutex);

                if (ok) {
                    send_logic_frame(seq++, scope_logic_get_rate(), s_cap_buf.logic, SCOPE_LOGIC_SAMPLES);
                    led_toggle();
                }
            }
        }

        /* Yield briefly so lower-priority OledTask gets scheduled cleanly */
        taskYIELD();
    }
}

/* ---------------- Task 3: OLED Live Status & RTOS Heap Monitor (Low Priority) ---------------- */
static void vOledTask(void *arg)
{
    (void)arg;
    oled_msg_t cur = { .mode = SCOPE_MODE_OSC, .rate_hz = 100000u };

    for (;;) {
        oled_msg_t incoming;
        if (xQueueReceive(g_oled_queue, &incoming, pdMS_TO_TICKS(1000)) == pdTRUE) {
            cur = incoming;
        }

        /* Never drive PB8/PB9 in passive logic mode (pins are user inputs) */
        if (cur.mode == SCOPE_MODE_LOGIC) {
            continue;
        }

        char line1[20];
        char line2[20];
        char *p = line1;
        if (cur.mode == SCOPE_MODE_OSC) {
            p = append_str(p, "MODE: OSC ");
        } else {
            p = append_str(p, "MODE: LOG ");
        }
        p = append_u32(p, cur.rate_hz / 1000u);
        (void)append_str(p, "K");

        p = line2;
        p = append_str(p, "HEAP: ");
        p = append_u32(p, (uint32_t)xPortGetFreeHeapSize());
        (void)append_str(p, "B");

        if (xSemaphoreTake(g_i2c_bus_mutex, pdMS_TO_TICKS(200)) == pdTRUE) {
            oled_draw_line(1u, line1);
            oled_draw_line(2u, line2);
            xSemaphoreGive(g_i2c_bus_mutex);
        }
    }
}

/* FreeRTOS safety hooks */
void vApplicationStackOverflowHook(TaskHandle_t xTask, char *pcTaskName)
{
    (void)xTask;
    (void)pcTaskName;
    taskDISABLE_INTERRUPTS();
    for (;;) {}
}

void vApplicationMallocFailedHook(void)
{
    taskDISABLE_INTERRUPTS();
    for (;;) {}
}

int main(void)
{
    /* FreeRTOS Cortex-M3 requirement: 4 preemption bits, 0 subpriority bits */
    NVIC_PriorityGroupConfig(NVIC_PriorityGroup_4);

    led_init();
    usart1_init(921600u);
    (void)oled_init();
    scope_test_pwm_init(1000u);
    scope_logic_init(500000u);
    scope_capture_init(100000u);

    g_dma_done_sem  = xSemaphoreCreateBinary();
    g_i2c_bus_mutex = xSemaphoreCreateMutex();
    g_oled_queue    = xQueueCreate(1u, sizeof(oled_msg_t));

    configASSERT(g_dma_done_sem != NULL);
    configASSERT(g_i2c_bus_mutex != NULL);
    configASSERT(g_oled_queue != NULL);

    it_register_dma_sem(g_dma_done_sem);

    BaseType_t ok = pdPASS;
    ok &= xTaskCreate(vCmdTask,       "Cmd",   256u, NULL, tskIDLE_PRIORITY + 3u, &g_cmd_task);
    ok &= xTaskCreate(vCaptureTxTask, "CapTx", 384u, NULL, tskIDLE_PRIORITY + 2u, &g_cap_task);
    ok &= xTaskCreate(vOledTask,      "Oled",  256u, NULL, tskIDLE_PRIORITY + 1u, NULL);
    configASSERT(ok == pdPASS);

    it_register_cmd_task(g_cmd_task);

    vTaskStartScheduler();

    /* Should never reach here */
    for (;;) {}
}

#include "stm32f10x.h"
#include "stm32f10x_it.h"

/*
 * Stage 0 bring-up firmware for STM32F103C8T6:
 * - On-board LED on PC13 blinks at 1 Hz (500 ms ON / 500 ms OFF, active-low)
 * - USART1 (PA9=TX, PA10=RX) @ 115200 8N1 prints a heartbeat message every 1 s
 * - Any byte received on USART1 is echoed back immediately
 */

static void led_init(void)
{
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOC, ENABLE);

    GPIO_InitTypeDef gpio;
    gpio.GPIO_Pin = GPIO_Pin_13;
    gpio.GPIO_Mode = GPIO_Mode_Out_PP;
    gpio.GPIO_Speed = GPIO_Speed_2MHz;
    GPIO_Init(GPIOC, &gpio);

    /* PC13 LED on BluePill / Jiangxie board is active-low */
    GPIO_SetBits(GPIOC, GPIO_Pin_13);
}

static void usart1_init(uint32_t baudrate)
{
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_USART1, ENABLE);

    GPIO_InitTypeDef gpio;
    /* PA9: USART1_TX */
    gpio.GPIO_Pin = GPIO_Pin_9;
    gpio.GPIO_Mode = GPIO_Mode_AF_PP;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOA, &gpio);

    /* PA10: USART1_RX */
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
    USART_Cmd(USART1, ENABLE);
}

static void usart1_putc(char ch)
{
    while (USART_GetFlagStatus(USART1, USART_FLAG_TXE) == RESET) {}
    USART_SendData(USART1, (uint16_t)ch);
}

static void usart1_puts(const char *s)
{
    while (*s) {
        usart1_putc(*s++);
    }
}

static void usart1_put_u32(uint32_t val)
{
    char buf[12];
    int i = 0;
    if (val == 0) {
        usart1_putc('0');
        return;
    }
    while (val > 0 && i < (int)sizeof(buf)) {
        buf[i++] = (char)('0' + (val % 10));
        val /= 10;
    }
    while (i > 0) {
        usart1_putc(buf[--i]);
    }
}

int main(void)
{
    /* Configure SysTick for 1 ms interrupt (72 MHz / 1000) */
    SysTick_Config(SystemCoreClock / 1000);

    led_init();
    usart1_init(115200);

    usart1_puts("\r\n[stm32-virtual-scope] boot ok (72MHz, USART1 115200)\r\n");

    uint32_t last_blink = millis();
    uint32_t last_hello = millis();
    uint8_t led_on = 0;

    while (1) {
        uint32_t now = millis();

        /* Echo any incoming UART byte */
        if (USART_GetFlagStatus(USART1, USART_FLAG_RXNE) != RESET) {
            uint16_t rx = USART_ReceiveData(USART1);
            usart1_putc((char)(rx & 0xFF));
        }

        /* Toggle PC13 every 500 ms */
        if ((uint32_t)(now - last_blink) >= 500) {
            last_blink = now;
            led_on = !led_on;
            if (led_on) {
                GPIO_ResetBits(GPIOC, GPIO_Pin_13);
            } else {
                GPIO_SetBits(GPIOC, GPIO_Pin_13);
            }
        }

        /* Print heartbeat every 1000 ms */
        if ((uint32_t)(now - last_hello) >= 1000) {
            last_hello = now;
            usart1_puts("hello from stm32-virtual-scope, uptime_ms=");
            usart1_put_u32(now);
            usart1_puts("\r\n");
        }
    }
}

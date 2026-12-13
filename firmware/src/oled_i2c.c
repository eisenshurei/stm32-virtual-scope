#include "oled_i2c.h"
#include "stm32f10x.h"

#define OLED_ADDR_WRITE 0x78u /* 7-bit 0x3C << 1 | 0 */

static uint8_t s_has_pullup = 0;
static uint8_t s_oled_present = 0;

/* Busy-wait ~10 us at 72 MHz (~50 kHz I2C clock, crisp for 500 kSps - 1 MSps logic capture) */
static void i2c_half_delay(void)
{
    for (volatile uint32_t i = 0; i < 90u; i++) {
        __NOP();
    }
}

static void scl_high(void) { GPIO_SetBits(GPIOB, GPIO_Pin_8); }
static void scl_low(void)  { GPIO_ResetBits(GPIOB, GPIO_Pin_8); }
static void sda_high(void) { GPIO_SetBits(GPIOB, GPIO_Pin_9); }
static void sda_low(void)  { GPIO_ResetBits(GPIOB, GPIO_Pin_9); }

static void sda_set_input_for_ack(void)
{
    if (s_has_pullup) {
        sda_high(); /* Open-drain release */
    } else {
        GPIO_InitTypeDef gpio;
        gpio.GPIO_Pin = GPIO_Pin_9;
        gpio.GPIO_Mode = GPIO_Mode_IPU;
        GPIO_Init(GPIOB, &gpio);
    }
}

static void sda_restore_output(void)
{
    if (!s_has_pullup) {
        GPIO_InitTypeDef gpio;
        gpio.GPIO_Pin = GPIO_Pin_9;
        gpio.GPIO_Mode = GPIO_Mode_Out_PP;
        gpio.GPIO_Speed = GPIO_Speed_50MHz;
        GPIO_Init(GPIOB, &gpio);
    }
}

void oled_bus_prepare(void)
{
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);

    /* Probe external pull-up with Open-Drain released high */
    GPIO_InitTypeDef gpio;
    gpio.GPIO_Pin = GPIO_Pin_8 | GPIO_Pin_9;
    gpio.GPIO_Mode = GPIO_Mode_Out_OD;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOB, &gpio);
    scl_high();
    sda_high();
    i2c_half_delay();

    if (GPIO_ReadInputDataBit(GPIOB, GPIO_Pin_8) == Bit_SET &&
        GPIO_ReadInputDataBit(GPIOB, GPIO_Pin_9) == Bit_SET) {
        s_has_pullup = 1;
    } else {
        s_has_pullup = 0;
        gpio.GPIO_Mode = GPIO_Mode_Out_PP;
        GPIO_Init(GPIOB, &gpio);
        scl_high();
        sda_high();
    }
}

static void i2c_start(void)
{
    sda_high();
    scl_high();
    i2c_half_delay();
    sda_low();
    i2c_half_delay();
    scl_low();
    i2c_half_delay();
}

static void i2c_stop(void)
{
    sda_low();
    i2c_half_delay();
    scl_high();
    i2c_half_delay();
    sda_high();
    i2c_half_delay();
}

/* Returns 1 if slave ACKed (SDA low), 0 if NACK. */
static int i2c_write_byte(uint8_t byte)
{
    for (int i = 7; i >= 0; i--) {
        if (byte & (1u << i)) {
            sda_high();
        } else {
            sda_low();
        }
        i2c_half_delay();
        scl_high();
        i2c_half_delay();
        scl_low();
    }

    sda_set_input_for_ack();
    i2c_half_delay();
    scl_high();
    i2c_half_delay();
    int ack = (GPIO_ReadInputDataBit(GPIOB, GPIO_Pin_9) == Bit_RESET) ? 1 : 0;
    scl_low();
    sda_restore_output();
    i2c_half_delay();
    return ack;
}

static int oled_write_cmds(const uint8_t *cmds, uint8_t len)
{
    i2c_start();
    int ack = i2c_write_byte(OLED_ADDR_WRITE);
    (void)i2c_write_byte(0x00u); /* Control byte: Co=0, D/C#=0 (commands) */
    for (uint8_t i = 0; i < len; i++) {
        (void)i2c_write_byte(cmds[i]);
    }
    i2c_stop();
    return ack;
}

/* Minimal 5x7 uppercase + digit + symbol bitmap font (ASCII 0x20..0x5A) */
static const uint8_t s_font5x7[][5] = {
    {0x00,0x00,0x00,0x00,0x00}, /* ' ' 0x20 */
    {0x00,0x00,0x5F,0x00,0x00}, /* '!' */
    {0x00,0x07,0x00,0x07,0x00}, /* '"' */
    {0x14,0x7F,0x14,0x7F,0x14}, /* '#' */
    {0x24,0x2A,0x7F,0x2A,0x12}, /* '$' */
    {0x23,0x13,0x08,0x64,0x62}, /* '%' */
    {0x36,0x49,0x55,0x22,0x50}, /* '&' */
    {0x00,0x05,0x03,0x00,0x00}, /* ''' */
    {0x00,0x1C,0x22,0x41,0x00}, /* '(' */
    {0x00,0x41,0x22,0x1C,0x00}, /* ')' */
    {0x14,0x08,0x3E,0x08,0x14}, /* '*' */
    {0x08,0x08,0x3E,0x08,0x08}, /* '+' */
    {0x00,0x50,0x30,0x00,0x00}, /* ',' */
    {0x08,0x08,0x08,0x08,0x08}, /* '-' */
    {0x00,0x60,0x60,0x00,0x00}, /* '.' */
    {0x20,0x10,0x08,0x04,0x02}, /* '/' */
    {0x3E,0x51,0x49,0x45,0x3E}, /* '0' */
    {0x00,0x42,0x7F,0x40,0x00}, /* '1' */
    {0x42,0x61,0x51,0x49,0x46}, /* '2' */
    {0x21,0x41,0x45,0x4B,0x31}, /* '3' */
    {0x18,0x14,0x12,0x7F,0x10}, /* '4' */
    {0x27,0x45,0x45,0x45,0x39}, /* '5' */
    {0x3C,0x4A,0x49,0x49,0x30}, /* '6' */
    {0x01,0x71,0x09,0x05,0x03}, /* '7' */
    {0x36,0x49,0x49,0x49,0x36}, /* '8' */
    {0x06,0x49,0x49,0x29,0x1E}, /* '9' */
    {0x00,0x36,0x36,0x00,0x00}, /* ':' */
    {0x00,0x56,0x36,0x00,0x00}, /* ';' */
    {0x08,0x14,0x22,0x41,0x00}, /* '<' */
    {0x14,0x14,0x14,0x14,0x14}, /* '=' */
    {0x00,0x41,0x22,0x14,0x08}, /* '>' */
    {0x02,0x01,0x51,0x09,0x06}, /* '?' */
    {0x32,0x49,0x79,0x41,0x3E}, /* '@' */
    {0x7E,0x11,0x11,0x11,0x7E}, /* 'A' */
    {0x7F,0x49,0x49,0x49,0x36}, /* 'B' */
    {0x3E,0x41,0x41,0x41,0x22}, /* 'C' */
    {0x7F,0x41,0x41,0x22,0x1C}, /* 'D' */
    {0x7F,0x49,0x49,0x49,0x41}, /* 'E' */
    {0x7F,0x09,0x09,0x09,0x01}, /* 'F' */
    {0x3E,0x41,0x49,0x49,0x7A}, /* 'G' */
    {0x7F,0x08,0x08,0x08,0x7F}, /* 'H' */
    {0x00,0x41,0x7F,0x41,0x00}, /* 'I' */
    {0x20,0x40,0x41,0x3F,0x01}, /* 'J' */
    {0x7F,0x08,0x14,0x22,0x41}, /* 'K' */
    {0x7F,0x40,0x40,0x40,0x40}, /* 'L' */
    {0x7F,0x02,0x0C,0x02,0x7F}, /* 'M' */
    {0x7F,0x04,0x08,0x10,0x7F}, /* 'N' */
    {0x3E,0x41,0x41,0x41,0x3E}, /* 'O' */
    {0x7F,0x09,0x09,0x09,0x06}, /* 'P' */
    {0x3E,0x41,0x51,0x21,0x5E}, /* 'Q' */
    {0x7F,0x09,0x19,0x29,0x46}, /* 'R' */
    {0x46,0x49,0x49,0x49,0x31}, /* 'S' */
    {0x01,0x01,0x7F,0x01,0x01}, /* 'T' */
    {0x3F,0x40,0x40,0x40,0x3F}, /* 'U' */
    {0x1F,0x20,0x40,0x20,0x1F}, /* 'V' */
    {0x3F,0x40,0x38,0x40,0x3F}, /* 'W' */
    {0x63,0x14,0x08,0x14,0x63}, /* 'X' */
    {0x07,0x08,0x70,0x08,0x07}, /* 'Y' */
    {0x61,0x51,0x49,0x45,0x43}  /* 'Z' */
};

static void oled_set_page(uint8_t page, uint8_t col)
{
    uint8_t cmds[3] = {
        (uint8_t)(0xB0u | (page & 0x07u)),
        (uint8_t)(col & 0x0Fu),
        (uint8_t)(0x10u | ((col >> 4) & 0x0Fu))
    };
    (void)oled_write_cmds(cmds, 3u);
}

static void oled_clear(void)
{
    for (uint8_t page = 0; page < 8u; page++) {
        oled_set_page(page, 0u);
        i2c_start();
        (void)i2c_write_byte(OLED_ADDR_WRITE);
        (void)i2c_write_byte(0x40u); /* Data stream */
        for (uint8_t x = 0; x < 128u; x++) {
            (void)i2c_write_byte(0x00u);
        }
        i2c_stop();
    }
}

int oled_init(void)
{
    oled_bus_prepare();
    if (!s_has_pullup) {
        s_oled_present = 0;
        return 0;
    }

    static const uint8_t init_seq[] = {
        0xAEu,       /* Display OFF */
        0xD5u, 0x80u,/* Clock divide ratio */
        0xA8u, 0x3Fu,/* Multiplex 64 */
        0xD3u, 0x00u,/* Display offset 0 */
        0x40u,       /* Start line 0 */
        0x8Du, 0x14u,/* Enable charge pump */
        0xA1u,       /* Segment remap */
        0xC8u,       /* COM scan dec */
        0xDAu, 0x12u,/* COM pins */
        0x81u, 0xCFu,/* Contrast */
        0xD9u, 0xF1u,/* Pre-charge */
        0xDBu, 0x30u,/* VCOMH */
        0xA4u,       /* Resume RAM content */
        0xA6u,       /* Normal display */
        0xAFu        /* Display ON */
    };

    int ack = oled_write_cmds(init_seq, (uint8_t)sizeof(init_seq));
    s_oled_present = (uint8_t)(ack ? 1 : 0);
    if (s_oled_present) {
        oled_clear();
        oled_draw_line(0u, "STM32 SCOPE V0.2");
        oled_draw_line(1u, "921600 BPS READY");
        oled_draw_line(2u, "I2C: PB8/PB9 ACK");
        oled_draw_line(3u, "UART: PB10 TEST");
    }
    return (int)s_oled_present;
}

void oled_emit_probe_transaction(void)
{
    static const uint8_t probe_cmds[] = { 0x81u, 0xCFu }; /* Set Contrast = 0xCF (safe, no flicker) */
    (void)oled_write_cmds(probe_cmds, (uint8_t)sizeof(probe_cmds));
}

void oled_draw_line(uint8_t row, const char *text)
{
    if (!s_oled_present || row >= 4u) {
        return;
    }
    oled_set_page((uint8_t)(row * 2u), 0u);
    i2c_start();
    (void)i2c_write_byte(OLED_ADDR_WRITE);
    (void)i2c_write_byte(0x40u);
    uint8_t col = 0;
    while (*text && col + 6u <= 128u) {
        char c = *text++;
        if (c >= 'a' && c <= 'z') {
            c = (char)(c - 'a' + 'A');
        }
        uint8_t idx = (c >= 0x20 && c <= 0x5A) ? (uint8_t)(c - 0x20) : 0u;
        for (uint8_t i = 0; i < 5u; i++) {
            (void)i2c_write_byte(s_font5x7[idx][i]);
        }
        (void)i2c_write_byte(0x00u);
        col += 6u;
    }
    while (col < 128u) {
        (void)i2c_write_byte(0x00u);
        col++;
    }
    i2c_stop();
}
